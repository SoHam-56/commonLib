`timescale 1ns / 100ps

// One SRAM bank as a dual-port macro sees it: a write on waddr_i and a read on raddr_i each cycle, the read word on rdata_o the cycle after
// and held until the next read. A separate module so synthesis can replace it by name with an OpenRAM 1rw1r macro of ROWS x WIDTH.
module ram_1w1r_sync #(
    parameter int ROWS      = 16,
    parameter int WIDTH     = 32,
    parameter int MASK_W    = WIDTH,
    parameter bit ZERO_INIT = 1'b0,
    parameter int RAW       = (ROWS > 1) ? $clog2(ROWS) : 1,
    parameter int MU        = WIDTH / MASK_W
) (
    input  logic             clk_i,
    input  logic             we_i,
    input  logic [  RAW-1:0] waddr_i,
    input  logic [   MU-1:0] wmask_i,
    input  logic [WIDTH-1:0] wdata_i,
    input  logic             re_i,
    input  logic [  RAW-1:0] raddr_i,
    output logic [WIDTH-1:0] rdata_o
);
  if (ROWS <= 64) begin : G_DIST  // as ram_1rw_sync
    (* ram_style = "distributed" *) logic [WIDTH-1:0] mem[ROWS];
    always @(posedge clk_i) begin
      if (we_i) for (int u = 0; u < MU; u++) if (wmask_i[u]) mem[waddr_i][u*MASK_W+:MASK_W] <= wdata_i[u*MASK_W+:MASK_W];
      if (re_i) rdata_o <= mem[raddr_i];
    end
`ifndef SYNTHESIS
`ifndef NO_ZERO_INIT
    if (ZERO_INIT) begin : G_INIT
      initial for (int i = 0; i < ROWS; i++) mem[i] = '0;
    end
`endif
`endif
  end else begin : G_AUTO
    logic [WIDTH-1:0] mem[ROWS];
    always @(posedge clk_i) begin
      if (we_i) for (int u = 0; u < MU; u++) if (wmask_i[u]) mem[waddr_i][u*MASK_W+:MASK_W] <= wdata_i[u*MASK_W+:MASK_W];
      if (re_i) rdata_o <= mem[raddr_i];
    end
`ifndef SYNTHESIS
`ifndef NO_ZERO_INIT
    if (ZERO_INIT) begin : G_INIT
      initial for (int i = 0; i < ROWS; i++) mem[i] = '0;
    end
`endif
`endif
  end
endmodule
