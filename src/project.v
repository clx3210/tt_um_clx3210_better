/*
 * Mini-FPGA (12-CLB Layered Reconfigurable Logic Fabric) for Tiny Tapeout
 *
 * Architecture:
 *   - 12 Configurable Logic Blocks (CLBs) arranged in 3 feed-forward stages x 4 CLBs
 *     - Stage 0: CLB[0..3]  (pool: {user_q[11:8], ui_in[3:0]})
 *     - Stage 1: CLB[4..7]  (pool: {ui_in[7:4],   clb_out[3:0]})
 *     - Stage 2: CLB[8..11] (pool: {user_q[11:8], clb_out[7:4]})
 *   - Each CLB contains:
 *     - 3-input LUT (8 config bits)
 *     - 1 bypassable user DFF (1 config bit: use_dff)
 *     - 3 x 8:1 input routing muxes (9 config bits: sel0, sel1, sel2)
 *     -> 18 config bits per CLB, 216 bits total
 *   - Mathematically guaranteed zero combinational loops (feedback only via user_q DFFs)
 *   - Single clock domain (cfg_clk is synchronously rising-edge detected on clk)
 *
 * Pinout:
 *   ui_in[7:0]  : User FPGA inputs IN[7:0]
 *   uo_out[3:0] : Stage 2 CLB outputs (CLB[8..11])
 *   uo_out[7:4] : Stage 1 CLB outputs (CLB[4..7])
 *   uio_in[0]   : cfg_en     (1 = shift bitstream & freeze user DFFs, 0 = run)
 *   uio_in[1]   : cfg_clk    (serial bitstream clock, sampled on clk)
 *   uio_in[2]   : cfg_data   (serial bitstream data in, MSB-first)
 *   uio_in[3]   : user_rst   (active-high sync reset of user DFFs only; keeps config)
 *   uio_in[4]   : user_pause (active-high hold for user DFFs)
 *   uio_out[5]  : cfg_out    (serial bitstream data out / loopback)
 *   uio_out[6]  : Stage 0 CLB[0] output
 *   uio_out[7]  : Stage 0 CLB[1] output
 */

`default_nettype none

module tt_um_clx3210_better (
  input  wire [7:0] ui_in,    // Dedicated inputs
  output wire [7:0] uo_out,   // Dedicated outputs
  input  wire [7:0] uio_in,   // IOs: Input path
  output wire [7:0] uio_out,  // IOs: Output path
  output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
  input  wire       ena,      // always 1 when powered
  input  wire       clk,      // system clock (up to 50 MHz)
  input  wire       rst_n     // active-low global reset
);

  localparam integer NUM_CLBS     = 12;
  localparam integer BITS_PER_CLB = 18;
  localparam integer TOTAL_CFG    = NUM_CLBS * BITS_PER_CLB; // 216 bits

  // Control signals from uio_in[4:0]
  wire cfg_en     = uio_in[0];
  wire cfg_clk_in = uio_in[1];
  wire cfg_data   = uio_in[2];
  wire user_rst   = uio_in[3];
  wire user_pause = uio_in[4];

  // Synchronous rising-edge detector for cfg_clk (keeps single clock domain for STA)
  reg  cfg_clk_d1;
  reg  cfg_clk_d2;
  wire cfg_clk_rise = cfg_clk_d1 && !cfg_clk_d2;

  // 216-bit configuration shift register and 12 user state flip-flops
  reg [TOTAL_CFG-1:0] cfg_reg;
  reg [NUM_CLBS-1:0]  user_q;

  // Combinational LUT outputs and final CLB outputs
  wire [NUM_CLBS-1:0] lut_out;
  wire [NUM_CLBS-1:0] clb_out;

  // Loop-free 8-signal routing pools for each stage
  wire [7:0] pool_s0 = {user_q[11:8], ui_in[3:0]};
  wire [7:0] pool_s1 = {ui_in[7:4],   clb_out[3:0]};
  wire [7:0] pool_s2 = {user_q[11:8], clb_out[7:4]};

  // Instantiate 12 CLBs across 3 feed-forward stages
  genvar i;
  generate
    for (i = 0; i < NUM_CLBS; i = i + 1) begin : gen_clb
      wire [7:0] lut_table = cfg_reg[i*BITS_PER_CLB + 7  : i*BITS_PER_CLB + 0];
      wire       use_dff   = cfg_reg[i*BITS_PER_CLB + 8];
      wire [2:0] sel0      = cfg_reg[i*BITS_PER_CLB + 11 : i*BITS_PER_CLB + 9];
      wire [2:0] sel1      = cfg_reg[i*BITS_PER_CLB + 14 : i*BITS_PER_CLB + 12];
      wire [2:0] sel2      = cfg_reg[i*BITS_PER_CLB + 17 : i*BITS_PER_CLB + 15];

      wire [7:0] stage_pool = (i < 4) ? pool_s0 :
                              (i < 8) ? pool_s1 : pool_s2;

      wire in0 = stage_pool[sel0];
      wire in1 = stage_pool[sel1];
      wire in2 = stage_pool[sel2];

      assign lut_out[i] = lut_table[{in2, in1, in0}];
      assign clb_out[i] = use_dff ? user_q[i] : lut_out[i];
    end
  endgenerate

  // Sequential configuration shifting & user DFF updates
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cfg_clk_d1 <= 1'b0;
      cfg_clk_d2 <= 1'b0;
      cfg_reg    <= {TOTAL_CFG{1'b0}};
      user_q     <= {NUM_CLBS{1'b0}};
    end else begin
      cfg_clk_d1 <= cfg_clk_in;
      cfg_clk_d2 <= cfg_clk_d1;

      if (cfg_en && cfg_clk_rise) begin
        cfg_reg <= {cfg_reg[TOTAL_CFG-2:0], cfg_data};
      end

      if (user_rst) begin
        user_q <= {NUM_CLBS{1'b0}};
      end else if (!cfg_en && !user_pause) begin
        user_q <= lut_out;
      end
    end
  end

  // Outputs
  assign uo_out  = {clb_out[7:4], clb_out[11:8]};
  assign uio_out = {clb_out[1], clb_out[0], cfg_reg[TOTAL_CFG-1], 5'b00000};
  assign uio_oe  = 8'b1110_0000;

  // Suppress unused input warnings
  wire _unused_ok = &{ena, uio_in[7:5]};

endmodule
