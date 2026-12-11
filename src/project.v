/*
 * NES-Class 4-Channel Stereo Chiptune Synthesizer + Standalone UART TX/RX
 * Target: Tiny Tapeout GF180 1x1 tile @ 25 MHz
 *
 * Modes (uio_in[0] = UART_MODE):
 *   - UART_MODE = 0 (Chiptune Synth Mode):
 *       4 hardware sound channels (2x Pulse, Triangle Bass, LFSR Noise Drums)
 *       controlled via 2-byte UART RX (ui_in[0]) or built-in 8-step demo (ui_in[2]=1).
 *       True stereo 1-bit Delta-Sigma DACs on uio_out[7] (L/Mono) & uio_out[6] (R).
 *       Live 7-segment VU meter on uo_out[6:0] + activity LED on uo_out[7].
 *   - UART_MODE = 1 (Standalone Bidirectional UART Mode):
 *       8N1 UART RX (ui_in[0]) latches received bytes onto uo_out[7:0] without
 *       modifying synth registers. 8N1 UART TX on uio_out[4] either auto-echoes
 *       RX bytes (ui_in[2]=1) or transmits {3'b010, ui_in[7:3]} on uio_in[1] rising edge.
 */

`default_nettype none

module tt_um_clx3210_better (
  input  wire [7:0] ui_in,    // Dedicated inputs
  output wire [7:0] uo_out,   // Dedicated outputs (VU meter or UART RX byte)
  input  wire [7:0] uio_in,   // IOs: Input path (UART_MODE, TX_SEND)
  output wire [7:0] uio_out,  // IOs: Output path (Audio L/R, UART_ACT, UART_TX)
  output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
  input  wire       ena,      // always 1 when powered
  input  wire       clk,      // 25 MHz system clock
  input  wire       rst_n     // active-low reset
);

  // -------------------------------------------------------------------------
  // Control Inputs
  // -------------------------------------------------------------------------
  wire uart_mode   = uio_in[0]; // 0: Chiptune Synth Mode, 1: Standalone UART TX/RX Mode
  wire tx_send_pin = uio_in[1]; // Rising edge triggers manual UART TX in Standalone mode

  wire uart_rx_pin = ui_in[0];
  wire baud_sel    = ui_in[1]; // 0: 115,200 baud (217 clks), 1: 31,250 baud (800 clks)
  wire demo_en     = !uart_mode && ui_in[2]; // Synth mode: built-in 8-step demo loop
  wire tx_echo_en  =  uart_mode && ui_in[2]; // UART mode: auto-echo RX bytes out TX
  wire mute_ch0    = ui_in[3];
  wire mute_ch1    = ui_in[4];
  wire mute_ch2    = ui_in[5];
  wire mute_ch3    = ui_in[6];
  wire stereo_en   = ui_in[7]; // 1: stereo panning, 0: mono on both L & R

  // -------------------------------------------------------------------------
  // Timing Dividers (25 MHz -> 24.414 kHz sample tick -> envelope & demo ticks)
  // -------------------------------------------------------------------------
  reg [9:0]  sample_cnt;
  wire       sample_tick = (sample_cnt == 10'd1023);

  reg [9:0]  env_cnt;
  reg [1:0]  decay_speed; // 0 = fastest (~190 Hz), 3 = slowest (~24 Hz)
  wire       env_base_tick = sample_tick && (env_cnt[6:0] == 7'h7F); // ~190.7 Hz

  wire env_tick = (decay_speed == 2'd0) ? env_base_tick :
                  (decay_speed == 2'd1) ? (env_base_tick && env_cnt[7]) :
                  (decay_speed == 2'd2) ? (env_base_tick && (env_cnt[8:7] == 2'b11)) :
                                          (env_base_tick && (env_cnt[9:7] == 3'b111));

  // Demo sequencer step (~8 steps/sec)
  reg        demo_en_prev;
  reg [1:0]  demo_div;
  reg [2:0]  demo_step;
  wire       demo_step_tick = env_base_tick && (env_cnt[9:7] == 3'b111) && (demo_div == 2'd2);
  wire       demo_trigger   = demo_en && (demo_step_tick || !demo_en_prev);

  // -------------------------------------------------------------------------
  // Half-Duplex UART RX + TX (8N1, 25 MHz clock, shared 10-bit baud counter)
  // -------------------------------------------------------------------------
  wire [9:0] baud_clks      = baud_sel ? 10'd799 : 10'd216;
  wire [9:0] baud_half_clks = baud_sel ? 10'd399 : 10'd108;

  reg        rx_d1, rx_d2;
  reg        uart_busy;
  reg [9:0]  uart_cnt;
  reg [3:0]  uart_bit;
  reg [7:0]  uart_shreg;

  reg [3:0]  cmd_addr;
  reg        cmd_armed;
  reg [1:0]  uart_act_cnt;

  wire       uart_byte_done = uart_busy && (uart_cnt == 10'd0) && (uart_bit == 4'd9);
  wire       uart_rx_valid  = uart_byte_done && (rx_d2 == 1'b1);

  reg        tx_send_d1;
  wire       tx_send_rise = tx_send_pin && !tx_send_d1;
  reg        tx_busy;
  reg [3:0]  tx_bit;
  reg [7:0]  tx_shreg;
  reg        tx_out;

  // -------------------------------------------------------------------------
  // 4-Channel Synth State Registers (13-bit phase @ 24.414 kHz, 3-bit vol)
  // -------------------------------------------------------------------------
  // Ch0: Pulse 1
  reg [12:0] ch0_phase;
  reg [6:0]  ch0_note;
  reg        ch0_duty; // 0: 25%, 1: 50%
  reg        ch0_decay;
  reg [2:0]  ch0_vol;

  // Ch1: Pulse 2
  reg [12:0] ch1_phase;
  reg [6:0]  ch1_note;
  reg        ch1_duty;
  reg        ch1_decay;
  reg [2:0]  ch1_vol;

  // Ch2: Triangle Bass
  reg [12:0] ch2_phase;
  reg [6:0]  ch2_note;
  reg        ch2_decay;
  reg [2:0]  ch2_vol;

  // Ch3: 9-bit LFSR Noise Drums
  reg [8:0]  lfsr;
  reg [4:0]  noise_cnt;
  reg [3:0]  ch3_rate;
  reg        ch3_short;
  reg        ch3_decay;
  reg [2:0]  ch3_vol;

  // -------------------------------------------------------------------------
  // Built-in 8-Step Demo Song ROM (C-major / A-minor upbeat chiptune loop)
  // -------------------------------------------------------------------------
  reg [6:0] demo_n0, demo_n1, demo_n2;
  always @(*) begin
    case (demo_step)
      3'd0: begin demo_n0 = 7'h50; demo_n1 = 7'h44; demo_n2 = 7'h30; end // C5, E4, C3
      3'd1: begin demo_n0 = 7'h54; demo_n1 = 7'h44; demo_n2 = 7'h30; end // E5
      3'd2: begin demo_n0 = 7'h57; demo_n1 = 7'h47; demo_n2 = 7'h37; end // G5, G4, G3
      3'd3: begin demo_n0 = 7'h60; demo_n1 = 7'h47; demo_n2 = 7'h37; end // C6
      3'd4: begin demo_n0 = 7'h59; demo_n1 = 7'h45; demo_n2 = 7'h35; end // A5, F4, F3
      3'd5: begin demo_n0 = 7'h57; demo_n1 = 7'h45; demo_n2 = 7'h35; end // G5
      3'd6: begin demo_n0 = 7'h55; demo_n1 = 7'h49; demo_n2 = 7'h39; end // F5, A4, A3
      3'd7: begin demo_n0 = 7'h54; demo_n1 = 7'h4B; demo_n2 = 7'h37; end // E5, B4, G3
    endcase
  end

  // -------------------------------------------------------------------------
  // Shared 12-TET Note-to-Phase-Increment Lookup + Shared 13-bit Phase Adder
  // fs = 24,414.06 Hz, 13-bit phase -> f = inc * 2.98023 Hz
  // -------------------------------------------------------------------------
  function [10:0] note_to_inc(input [6:0] note);
    reg [10:0] base_inc;
    begin
      case (note[3:0])
        4'd0:  base_inc = 11'd702;  // C7  2093.0 Hz
        4'd1:  base_inc = 11'd744;  // C#7 2217.5 Hz
        4'd2:  base_inc = 11'd788;  // D7  2349.3 Hz
        4'd3:  base_inc = 11'd835;  // D#7 2489.0 Hz
        4'd4:  base_inc = 11'd885;  // E7  2637.0 Hz
        4'd5:  base_inc = 11'd937;  // F7  2793.8 Hz
        4'd6:  base_inc = 11'd993;  // F#7 2960.0 Hz
        4'd7:  base_inc = 11'd1052; // G7  3136.0 Hz
        4'd8:  base_inc = 11'd1115; // G#7 3322.4 Hz
        4'd9:  base_inc = 11'd1181; // A7  3520.0 Hz
        4'd10: base_inc = 11'd1251; // A#7 3729.3 Hz
        4'd11: base_inc = 11'd1326; // B7  3951.1 Hz
        default: base_inc = 11'd0;
      endcase
      note_to_inc = (note == 7'd0) ? 11'd0 : (base_inc >> (3'd7 - note[6:4]));
    end
  endfunction

  wire [6:0]  active_note  = (sample_cnt[1:0] == 2'd0) ? ch0_note :
                             (sample_cnt[1:0] == 2'd1) ? ch1_note : ch2_note;
  wire [12:0] active_phase = (sample_cnt[1:0] == 2'd0) ? ch0_phase :
                             (sample_cnt[1:0] == 2'd1) ? ch1_phase : ch2_phase;
  wire [12:0] next_phase   = active_phase + {2'b00, note_to_inc(active_note)};

  // -------------------------------------------------------------------------
  // Waveform Synthesis & Compact 6-bit Stereo Mixer (Zero Multipliers!)
  // -------------------------------------------------------------------------
  wire p0_hi = ch0_duty ? !ch0_phase[12] : (ch0_phase[12:11] == 2'b00);
  wire p1_hi = ch1_duty ? !ch1_phase[12] : (ch1_phase[12:11] == 2'b00);

  wire [2:0] s0 = (mute_ch0 || ch0_note == 7'd0 || !p0_hi) ? 3'd0 : ch0_vol;
  wire [2:0] s1 = (mute_ch1 || ch1_note == 7'd0 || !p1_hi) ? 3'd0 : ch1_vol;

  wire [2:0] tri_raw = ch2_phase[12] ? ~ch2_phase[11:9] : ch2_phase[11:9];
  wire [2:0] s2 = (mute_ch2 || ch2_note == 7'd0 || ch2_vol == 3'd0) ? 3'd0 :
                  ch2_vol[2] ? tri_raw : {1'b0, tri_raw[2:1]};

  wire [2:0] s3 = (mute_ch3 || !lfsr[0]) ? 3'd0 : ch3_vol;

  // Compact mixer (max = 7 * 8 = 56, fits in 6 bits -> 7-bit Delta-Sigma DAC!)
  // Mono:   L = R = 2*s0 + 2*s1 + 2*s2 + 2*s3
  // Stereo: L     = 3*s0 + 1*s1 + 2*s2 + 2*s3 (Ch0 3:1 Left, Ch1 1:3 Right)
  //         R     = 1*s0 + 3*s1 + 2*s2 + 2*s3
  wire [4:0] center = {1'b0, s2, 1'b0} + {1'b0, s3, 1'b0}; // 2*(s2+s3), max 28
  wire [4:0] l_pan  = stereo_en ? ({1'b0, s0, 1'b0} + {2'b00, s0} + {2'b00, s1})
                                : ({1'b0, s0, 1'b0} + {1'b0, s1, 1'b0});
  wire [4:0] r_pan  = stereo_en ? ({1'b0, s1, 1'b0} + {2'b00, s1} + {2'b00, s0})
                                : ({1'b0, s0, 1'b0} + {1'b0, s1, 1'b0});

  wire [5:0] mix_l  = {1'b0, center} + {1'b0, l_pan}; // 0..56 (out of 64)
  wire [5:0] mix_r  = {1'b0, center} + {1'b0, r_pan}; // 0..56 (out of 64)

  // -------------------------------------------------------------------------
  // Stereo 1-Bit Delta-Sigma DACs (6-bit input, 25 MHz oversampling)
  // -------------------------------------------------------------------------
  reg  [5:0] dac_acc_l, dac_acc_r;
  reg        dac_out_l, dac_out_r;
  wire [6:0] dac_sum_l = {1'b0, dac_acc_l} + {1'b0, mix_l};
  wire [6:0] dac_sum_r = {1'b0, dac_acc_r} + {1'b0, mix_r};

  // -------------------------------------------------------------------------
  // Sequential Logic (Single 25 MHz Clock Domain, Native GF180 Async Reset)
  // -------------------------------------------------------------------------
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sample_cnt   <= 10'd0;
      env_cnt      <= 10'd0;
      decay_speed  <= 2'd1;
      demo_en_prev <= 1'b0;
      demo_div     <= 2'd0;
      demo_step    <= 3'd0;

      rx_d1        <= 1'b1;
      rx_d2        <= 1'b1;
      uart_busy    <= 1'b0;
      uart_cnt     <= 10'd0;
      uart_bit     <= 4'd0;
      uart_shreg   <= 8'd0;
      cmd_addr     <= 4'd0;
      cmd_armed    <= 1'b0;
      uart_act_cnt <= 2'd0;

      tx_send_d1   <= 1'b0;
      tx_busy      <= 1'b0;
      tx_bit       <= 4'd0;
      tx_shreg     <= 8'd0;
      tx_out       <= 1'b1;

      ch0_phase    <= 13'd0;
      ch0_note     <= 7'd0;
      ch0_duty     <= 1'b0;
      ch0_decay    <= 1'b0;
      ch0_vol      <= 3'd0;

      ch1_phase    <= 13'd0;
      ch1_note     <= 7'd0;
      ch1_duty     <= 1'b1;
      ch1_decay    <= 1'b0;
      ch1_vol      <= 3'd0;

      ch2_phase    <= 13'd0;
      ch2_note     <= 7'd0;
      ch2_decay    <= 1'b0;
      ch2_vol      <= 3'd0;

      lfsr         <= 9'h1FF;
      noise_cnt    <= 5'd0;
      ch3_rate     <= 4'd2;
      ch3_short    <= 1'b0;
      ch3_decay    <= 1'b0;
      ch3_vol      <= 3'd0;

      dac_acc_l    <= 6'd0;
      dac_acc_r    <= 6'd0;
      dac_out_l    <= 1'b0;
      dac_out_r    <= 1'b0;
    end else begin
      // 1. Delta-Sigma DACs update every 25 MHz clock
      dac_acc_l <= dac_sum_l[5:0];
      dac_out_l <= dac_sum_l[6];
      dac_acc_r <= dac_sum_r[5:0];
      dac_out_r <= dac_sum_r[6];

      // 2. Sample, Envelope, and Demo timing counters
      sample_cnt <= sample_cnt + 10'd1;

      // Time-multiplexed phase updates using ONE shared 13-bit adder + pitch ROM
      if (sample_cnt == 10'd0)
        ch0_phase <= next_phase;
      else if (sample_cnt == 10'd1)
        ch1_phase <= next_phase;
      else if (sample_cnt == 10'd2)
        ch2_phase <= next_phase;

      if (sample_tick) begin
        env_cnt <= env_cnt + 10'd1;
        if (noise_cnt == 5'd0) begin
          noise_cnt <= {ch3_rate, 1'b0};
          lfsr <= {ch3_short ? (lfsr[0] ^ lfsr[3]) : (lfsr[0] ^ lfsr[4]), lfsr[8:1]};
        end else begin
          noise_cnt <= noise_cnt - 5'd1;
        end
      end

      if (env_base_tick) begin
        if (uart_act_cnt != 2'd0)
          uart_act_cnt <= uart_act_cnt - 2'd1;
        if (env_cnt[9:7] == 3'b111) begin
          if (demo_div == 2'd2) begin
            demo_div <= 2'd0;
            if (demo_en)
              demo_step <= demo_step + 3'd1;
          end else begin
            demo_div <= demo_div + 2'd1;
          end
        end
      end

      // 3. Hardware Auto-Decay Envelopes
      if (env_tick) begin
        if (ch0_decay && ch0_vol != 3'd0) ch0_vol <= ch0_vol - 3'd1;
        if (ch1_decay && ch1_vol != 3'd0) ch1_vol <= ch1_vol - 3'd1;
        if (ch2_decay && ch2_vol != 3'd0) ch2_vol <= ch2_vol - 3'd1;
        if (ch3_decay && ch3_vol != 3'd0) ch3_vol <= ch3_vol - 3'd1;
      end

      // 4. Built-in Demo Sequencer
      demo_en_prev <= demo_en;
      if (demo_trigger) begin
        ch0_note  <= demo_n0;
        ch0_duty  <= 1'b0;
        ch0_decay <= 1'b1;
        ch0_vol   <= 3'd6;

        ch1_note  <= demo_n1;
        ch1_duty  <= 1'b1;
        ch1_decay <= 1'b1;
        ch1_vol   <= 3'd5;

        ch2_note  <= demo_n2;
        ch2_decay <= 1'b0;
        ch2_vol   <= 3'd6;

        ch3_rate  <= demo_step[0] ? 4'd1 : 4'd5;
        ch3_short <= (demo_step == 3'd6);
        ch3_decay <= 1'b1;
        ch3_vol   <= demo_step[0] ? 3'd3 : 3'd6;
      end

      // 5. Half-Duplex UART RX & TX (shares single 10-bit baud counter uart_cnt)
      rx_d1      <= uart_rx_pin;
      rx_d2      <= rx_d1;
      tx_send_d1 <= tx_send_pin;

      if (uart_busy) begin
        if (uart_cnt == 10'd0) begin
          if (uart_bit == 4'd0) begin
            if (rx_d2 == 1'b0) begin
              uart_bit <= 4'd1;
              uart_cnt <= baud_clks;
            end else begin
              uart_busy <= 1'b0;
            end
          end else if (uart_bit <= 4'd8) begin
            uart_shreg <= {rx_d2, uart_shreg[7:1]};
            uart_bit   <= uart_bit + 4'd1;
            uart_cnt   <= baud_clks;
          end else begin
            uart_busy <= 1'b0;
            if (uart_mode && tx_echo_en && (rx_d2 == 1'b1)) begin
              tx_busy  <= 1'b1;
              tx_shreg <= uart_shreg;
              tx_bit   <= 4'd0;
              uart_cnt <= baud_clks;
              tx_out   <= 1'b0; // Start bit
            end
          end
        end else begin
          uart_cnt <= uart_cnt - 10'd1;
        end
      end else if (tx_busy) begin
        if (uart_cnt == 10'd0) begin
          uart_cnt <= baud_clks;
          if (tx_bit < 4'd8) begin
            tx_out   <= tx_shreg[0];
            tx_shreg <= {1'b1, tx_shreg[7:1]};
            tx_bit   <= tx_bit + 4'd1;
          end else if (tx_bit == 4'd8) begin
            tx_out <= 1'b1; // Stop bit
            tx_bit <= 4'd9;
          end else begin
            tx_busy <= 1'b0;
            tx_out  <= 1'b1;
          end
        end else begin
          uart_cnt <= uart_cnt - 10'd1;
        end
      end else begin
        tx_out <= 1'b1;
        if (rx_d2 == 1'b0) begin
          uart_busy <= 1'b1;
          uart_cnt  <= baud_half_clks;
          uart_bit  <= 4'd0;
        end else if (uart_mode && !tx_echo_en && tx_send_rise) begin
          tx_busy  <= 1'b1;
          tx_shreg <= {3'b010, ui_in[7:3]};
          tx_bit   <= 4'd0;
          uart_cnt <= baud_clks;
          tx_out   <= 1'b0; // Start bit
        end
      end

      // 6. 2-Byte Synth Register Parser (Synth Mode only)
      if (uart_rx_valid) begin
        uart_act_cnt <= 2'd3;
        if (!uart_mode) begin
          if (uart_shreg[7]) begin
            cmd_addr  <= uart_shreg[3:0];
            cmd_armed <= 1'b1;
          end else if (cmd_armed) begin
            cmd_armed <= 1'b0;
            case (cmd_addr)
              4'd0: ch0_note <= uart_shreg[6:0];
              4'd1: begin
                ch0_duty  <= uart_shreg[6];
                ch0_decay <= uart_shreg[4];
                ch0_vol   <= uart_shreg[3:1];
              end
              4'd2: ch1_note <= uart_shreg[6:0];
              4'd3: begin
                ch1_duty  <= uart_shreg[6];
                ch1_decay <= uart_shreg[4];
                ch1_vol   <= uart_shreg[3:1];
              end
              4'd4: ch2_note <= uart_shreg[6:0];
              4'd5: begin
                ch2_decay <= uart_shreg[4];
                ch2_vol   <= uart_shreg[3:1];
              end
              4'd6: begin
                ch3_short <= uart_shreg[4];
                ch3_rate  <= uart_shreg[3:0];
              end
              4'd7: begin
                ch3_decay <= uart_shreg[4];
                ch3_vol   <= uart_shreg[3:1];
              end
              4'd8: decay_speed <= uart_shreg[1:0];
              default: ;
            endcase
          end
        end
      end
    end
  end

  // -------------------------------------------------------------------------
  // Live 7-Segment / Bargraph VU Meter on uo_out[7:0]
  // -------------------------------------------------------------------------
  wire [2:0] vu_lvl = mix_l[5:3];
  reg  [6:0] vu_bar;
  always @(*) begin
    case (vu_lvl)
      3'd0: vu_bar = 7'b0000000;
      3'd1: vu_bar = 7'b0000001;
      3'd2: vu_bar = 7'b0000011;
      3'd3: vu_bar = 7'b0000111;
      3'd4: vu_bar = 7'b0001111;
      3'd5: vu_bar = 7'b0011111;
      3'd6: vu_bar = 7'b0111111;
      3'd7: vu_bar = 7'b1111111;
    endcase
  end

  wire uart_act = (uart_act_cnt != 2'd0);

  assign uo_out  = uart_mode ? uart_shreg : {uart_act | (demo_en & demo_step[0]), vu_bar};
  assign uio_out = {dac_out_l, dac_out_r, uart_act, tx_out, 4'b0000};
  assign uio_oe  = 8'b1111_0000;

  // Suppress unused input warnings
  wire _unused_ok = &{ena, uio_in[7:2]};

endmodule
