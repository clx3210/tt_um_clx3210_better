/*
 * Covert DSSS + FHSS LoRa Baseband Scrambler, Correlator & SX1262 SPI Hopper
 * Target: Tiny Tapeout GF180MCU 1x1 tile @ 25 MHz (5V / 3.3V native I/O)
 *
 * Architecture (~135 FFs):
 *   1. 80-bit Grain-inspired Non-Linear Keystream Generator:
 *      - 40-bit maximal-length LFSR (x^40 + x^21 + x^19 + x^2 + 1)
 *      - 40-bit non-linear NLFSR with quadratic & cubic feedback + LFSR mixing
 *      - Non-linear output filter h(x) resistant to Berlekamp-Massey / linear attacks
 *      - Volatile 80-bit serial ephemeral key loader (KEY_LOAD, KEY_CLK, KEY_DATA)
 *   2. TX DSSS Scrambler (MODE_RX = 0):
 *      - XORs slow MCU payload bits (DATA_IN) with high-speed non-linear chips
 *      - Drives LoRa DIO2 Direct-FSK modulation pin (DIO2_TX)
 *      - Programmable chip rate (clk/16, /32, /64, /256) & SF (128 or 1024 chips/bit)
 *   3. RX 1-Bit Sliding Correlator & Auto-Acquisition (MODE_RX = 1):
 *      - Integrates signed correlation against local NLFSR sequence over SF chips
 *      - Recovers payload bit (RX_DATA) + lock flag (RX_LOCK) even under heavy noise/jamming
 *      - Automatic 1-chip phase-slip acquisition when unlocked (AUTO_ACQ = 1)
 *   4. Autonomous SX1262 SPI Frequency-Hopping Controller (HOP_EN = 1):
 *      - Issues cycle-accurate 5-byte SX1262 SetRfFrequency (0x86) SPI bursts
 *      - Hops across 16 non-linear pseudo-random 915 MHz ISM channels (915.00-918.75 MHz)
 */

`default_nettype none

module tt_um_clx3210_better (
  input  wire [7:0] ui_in,    // Dedicated inputs
  output wire [7:0] uo_out,   // Dedicated outputs
  input  wire [7:0] uio_in,   // IOs: Input path
  output wire [7:0] uio_out,  // IOs: Output path
  output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
  input  wire       ena,      // always 1 when powered
  input  wire       clk,      // 25 MHz system clock
  input  wire       rst_n     // active-low global reset
);

  // -------------------------------------------------------------------------
  // Control Inputs
  // -------------------------------------------------------------------------
  wire       data_in    = ui_in[0];   // TX payload bit or RX demodulated DIO2
  wire       mode_rx    = ui_in[1];   // 0 = TX DSSS, 1 = RX Correlator
  wire       hop_en     = ui_in[2];   // 1 = Autonomous SX1262 SPI freq hopping
  wire [1:0] rate_sel   = ui_in[4:3]; // Chip divider: 00=/16, 01=/32, 10=/64, 11=/256
  wire       sf_sel     = ui_in[5];   // Spreading factor: 0=128, 1=1024 chips/bit
  wire       auto_acq   = ui_in[6];   // 1 = Auto 1-chip phase slip when RX unlocked
  wire       run_en     = ui_in[7];   // 1 = Run, 0 = Hold/pause

  wire       key_load   = uio_in[0];  // 1 = Shift 80-bit ephemeral key into NLFSR/LFSR
  wire       key_clk    = uio_in[1];  // Serial key clock (sync edge-detected)
  wire       key_data   = uio_in[2];  // Serial key data in
  wire       phase_slip = uio_in[3];  // Rising edge: manual phase slip (RX) / hop (TX)

  // -------------------------------------------------------------------------
  // Synchronous Edge Detectors (Single Clock Domain)
  // -------------------------------------------------------------------------
  reg  key_clk_d1, key_clk_d2;
  wire key_clk_rise = key_clk_d1 && !key_clk_d2;

  reg  slip_d1, slip_d2;
  wire slip_rise = slip_d1 && !slip_d2;

  reg  rx_d1, rx_d2;

  // -------------------------------------------------------------------------
  // 80-Bit Grain-Style NLFSR + LFSR Keystream Generator
  // -------------------------------------------------------------------------
  reg [39:0] lfsr;
  reg [39:0] nlfsr;

  // Primitive 40-bit LFSR feedback (with all-zero lockup guard)
  wire lfsr_zero = (lfsr == 40'd0);
  wire lfsr_fb   = lfsr[0] ^ lfsr[2] ^ lfsr[19] ^ lfsr[21] ^ lfsr_zero;

  // Non-linear 40-bit NLFSR feedback (linear + quadratic + cubic + LFSR injection)
  wire nlfsr_fb  = lfsr[0] ^
                   nlfsr[0] ^ nlfsr[7] ^ nlfsr[15] ^ nlfsr[24] ^ nlfsr[31] ^
                   (nlfsr[35] & nlfsr[27]) ^
                   (nlfsr[19] & nlfsr[11]) ^
                   (nlfsr[29] & nlfsr[13] & nlfsr[5]);

  // Non-linear output filter h(x)
  wire chip_bit  = nlfsr[0] ^ lfsr[12] ^
                   (nlfsr[9]  & lfsr[25]) ^
                   (nlfsr[22] & lfsr[37]) ^
                   (lfsr[5]   & lfsr[31] & nlfsr[33]);

  // 4-bit non-linear hop channel derived from state
  wire [3:0] next_hop_ch = {nlfsr[38] ^ lfsr[17],
                            lfsr[27]  ^ nlfsr[18],
                            nlfsr[14] ^ lfsr[3],
                            lfsr[6]   ^ nlfsr[30]};

  // -------------------------------------------------------------------------
  // Chip Rate Divider & Symbol Window Counter
  // -------------------------------------------------------------------------
  reg [7:0] chip_div;
  reg [9:0] sym_cnt;

  wire [7:0] div_limit = (rate_sel == 2'd0) ? 8'd15  :
                         (rate_sel == 2'd1) ? 8'd31  :
                         (rate_sel == 2'd2) ? 8'd63  : 8'd255;

  wire [9:0] sf_limit  = sf_sel ? 10'd1023 : 10'd127;
  wire       chip_tick = run_en && !key_load && (chip_div == div_limit);
  wire       sym_end   = chip_tick && (sym_cnt == sf_limit);

  // -------------------------------------------------------------------------
  // TX Scrambler & RX 1-Bit Sliding Correlator
  // -------------------------------------------------------------------------
  reg        dio2_tx;
  reg        sym_strobe;
  reg        chip_clk_out;

  reg [10:0] corr_acc;     // Signed accumulator (-1024 .. +1023)
  reg        rx_data_out;
  reg        rx_lock;
  reg        slip_pending; // Hold NLFSR for 1 chip on next tick to slip phase

  wire       rx_match    = ~(rx_d2 ^ chip_bit);
  wire [10:0] corr_step  = rx_match ? (corr_acc + 11'd1) : (corr_acc - 11'd1);
  wire [10:0] corr_abs   = corr_step[10] ? (~corr_step + 11'd1) : corr_step;
  // Lock threshold: >= 50% correlation (64 for SF=128, 512 for SF=1024)
  wire       corr_locked = sf_sel ? (corr_abs >= 11'd512) : (corr_abs >= 11'd64);

  // -------------------------------------------------------------------------
  // Autonomous SX1262 SPI Frequency-Hopping Master (Mode 0, clk/4 = 6.25 MHz)
  // Sends 5-byte SetRfFrequency: [0x86, 0x39, 0x30 + 4*hop_ch, 0x00, 0x00]
  // Channels: 915.00 MHz .. 918.75 MHz in exact 250 kHz steps (US ISM band)
  // -------------------------------------------------------------------------
  reg        spi_busy;
  reg [1:0]  spi_div;
  reg [5:0]  spi_bit;      // 0..39 (40 bits MSB-first)
  reg [3:0]  hop_ch;
  reg        spi_nss;
  reg        spi_sck;
  reg        spi_mosi;

  wire [5:0] freq_b2_hi = 6'h0C + {2'b00, hop_ch}; // 0x0C..0x1B -> <<2 = 0x30..0x6C
  wire [7:0] freq_byte2 = {freq_b2_hi, 2'b00};

  // Combinational mux for current SPI byte & bit (zero 40-bit shift register!)
  reg  [7:0] spi_cur_byte;
  always @(*) begin
    case (spi_bit[5:3])
      3'd0:    spi_cur_byte = 8'h86;      // SX1262 SetRfFrequency opcode
      3'd1:    spi_cur_byte = 8'h39;      // 915 MHz MSB
      3'd2:    spi_cur_byte = freq_byte2; // 915.00 + hop_ch * 0.25 MHz
      default: spi_cur_byte = 8'h00;      // Lower 16 bits = 0x0000
    endcase
  end
  wire spi_next_bit = spi_cur_byte[3'd7 - spi_bit[2:0]];

  wire hop_trigger = !key_load && !spi_busy &&
                     ((hop_en && sym_end) || (!mode_rx && slip_rise));

  // -------------------------------------------------------------------------
  // Sequential Logic (Single 25 MHz Clock Domain, Async Active-Low Reset)
  // -------------------------------------------------------------------------
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      key_clk_d1   <= 1'b0;
      key_clk_d2   <= 1'b0;
      slip_d1      <= 1'b0;
      slip_d2      <= 1'b0;
      rx_d1        <= 1'b0;
      rx_d2        <= 1'b0;

      // Non-zero default seed (overwritten at boot via KEY_LOAD/KEY_CLK/KEY_DATA)
      lfsr         <= 40'hA5_3C9E_71D5;
      nlfsr        <= 40'h5A_C361_8E2B;

      chip_div     <= 8'd0;
      sym_cnt      <= 10'd0;
      dio2_tx      <= 1'b0;
      sym_strobe   <= 1'b0;
      chip_clk_out <= 1'b0;

      corr_acc     <= 11'd0;
      rx_data_out  <= 1'b0;
      rx_lock      <= 1'b0;
      slip_pending <= 1'b0;

      spi_busy     <= 1'b0;
      spi_div      <= 2'd0;
      spi_bit      <= 6'd0;
      hop_ch       <= 4'd0;
      spi_nss      <= 1'b1;
      spi_sck      <= 1'b0;
      spi_mosi     <= 1'b0;
    end else begin
      // Synchronizers
      key_clk_d1 <= key_clk;
      key_clk_d2 <= key_clk_d1;
      slip_d1    <= phase_slip;
      slip_d2    <= slip_d1;
      rx_d1      <= data_in;
      rx_d2      <= rx_d1;

      // 1. Ephemeral 80-bit Key Shift-In Mode
      if (key_load) begin
        chip_div     <= 8'd0;
        sym_cnt      <= 10'd0;
        corr_acc     <= 11'd0;
        rx_lock      <= 1'b0;
        slip_pending <= 1'b0;
        sym_strobe   <= 1'b0;
        chip_clk_out <= 1'b0;

        if (key_clk_rise) begin
          nlfsr <= {nlfsr[38:0], lfsr[39]};
          lfsr  <= {lfsr[38:0],  key_data};
        end
      end else if (run_en) begin
        // Manual phase slip request in RX mode
        if (mode_rx && slip_rise)
          slip_pending <= 1'b1;

        // Chip rate divider
        if (chip_div == div_limit) begin
          chip_div     <= 8'd0;
          chip_clk_out <= 1'b1;
        end else begin
          chip_div     <= chip_div + 8'd1;
          if (chip_div == {1'b0, div_limit[7:1]})
            chip_clk_out <= 1'b0;
        end

        // Chip-rate datapath (TX scrambler + RX correlator + NLFSR step)
        if (chip_tick) begin
          // TX output: payload XOR non-linear chip
          dio2_tx    <= data_in ^ chip_bit;
          sym_strobe <= (sym_cnt == sf_limit);

          // Advance NLFSR/LFSR unless holding 1 chip for RX phase slip
          if (slip_pending) begin
            slip_pending <= 1'b0;
          end else begin
            lfsr  <= {lfsr_fb,  lfsr[39:1]};
            nlfsr <= {nlfsr_fb, nlfsr[39:1]};
          end

          // Symbol window & RX sliding correlator
          if (sym_cnt == sf_limit) begin
            sym_cnt <= 10'd0;
            if (mode_rx) begin
              rx_data_out <= corr_step[10]; // Sign bit: +corr -> 0, -corr -> 1
              rx_lock     <= corr_locked;
              corr_acc    <= 11'd0;
              if (auto_acq && !corr_locked)
                slip_pending <= 1'b1;
            end else begin
              corr_acc <= 11'd0;
            end
          end else begin
            sym_cnt <= sym_cnt + 10'd1;
            if (mode_rx)
              corr_acc <= corr_step;
          end
        end
      end else begin
        sym_strobe   <= 1'b0;
        chip_clk_out <= 1'b0;
      end

      // 2. Autonomous SX1262 SPI Frequency-Hopping Master
      if (hop_trigger) begin
        hop_ch   <= next_hop_ch;
        spi_busy <= 1'b1;
        spi_nss  <= 1'b0;
        spi_sck  <= 1'b0;
        spi_div  <= 2'd0;
        spi_bit  <= 6'd0;
        spi_mosi <= 1'b1; // MSB of 0x86 is 1
      end else if (spi_busy) begin
        spi_div <= spi_div + 2'd1;
        if (spi_div == 2'd0) begin
          spi_mosi <= spi_next_bit;
          spi_sck  <= 1'b0;
        end else if (spi_div == 2'd2) begin
          spi_sck  <= 1'b1; // Rising edge: SX1262 samples MOSI
        end else if (spi_div == 2'd3) begin
          spi_sck  <= 1'b0;
          if (spi_bit == 6'd39) begin
            spi_busy <= 1'b0;
            spi_nss  <= 1'b1;
            spi_mosi <= 1'b0;
          end else begin
            spi_bit <= spi_bit + 6'd1;
          end
        end
      end
    end
  end

  // -------------------------------------------------------------------------
  // Pin Assignments
  // -------------------------------------------------------------------------
  assign uo_out  = {hop_ch, sym_strobe, rx_lock, rx_data_out, dio2_tx};
  assign uio_out = {chip_clk_out, spi_mosi, spi_sck, spi_nss, 4'b0000};
  assign uio_oe  = 8'b1111_0000;

  // Suppress unused input warnings
  wire _unused_ok = &{ena, uio_in[7:4]};

endmodule
