`timescale 1ns / 100ps

// One SRAM bank as a single-port macro sees it: a read or a write per cycle on addr_i (a write wins), the read word on rdata_o the cycle
// after and held until the next read. A separate module so synthesis can replace it by name with an OpenRAM 1rw macro of ROWS x WIDTH.
module ram_1rw_sync #(
    parameter int ROWS      = 16,
    parameter int WIDTH     = 32,
    parameter int MASK_W    = WIDTH,
    parameter bit ZERO_INIT = 1'b0,
    parameter int RAW       = (ROWS > 1) ? $clog2(ROWS) : 1,
    parameter int MU        = WIDTH / MASK_W
) (
    input  logic             clk_i,
    input  logic             we_i,
    input  logic             re_i,
    input  logic [  RAW-1:0] addr_i,
    input  logic [   MU-1:0] wmask_i,
    input  logic [WIDTH-1:0] wdata_i,
    output logic [WIDTH-1:0] rdata_o
);
  // FPGA: a bank of up to 64 rows in LUT RAM (Vivado would give a few hundred bits a whole block RAM); deeper ones as Vivado chooses.
  // Literal attributes (Vivado takes no parameter there); other tools ignore them, and an ASIC flow replaces the module by name.
  if (ROWS <= 64) begin : G_DIST
    (* ram_style = "distributed" *) logic [WIDTH-1:0] mem[ROWS];
    always @(posedge clk_i)
      if (we_i) begin
        for (int u = 0; u < MU; u++) if (wmask_i[u]) mem[addr_i][u*MASK_W+:MASK_W] <= wdata_i[u*MASK_W+:MASK_W];
      end else if (re_i) rdata_o <= mem[addr_i];
`ifndef SYNTHESIS
`ifndef NO_ZERO_INIT
    if (ZERO_INIT) begin : G_INIT
      initial for (int i = 0; i < ROWS; i++) mem[i] = '0;
    end
`endif
`endif
  end else begin : G_AUTO
    logic [WIDTH-1:0] mem[ROWS];
    always @(posedge clk_i)
      if (we_i) begin
        for (int u = 0; u < MU; u++) if (wmask_i[u]) mem[addr_i][u*MASK_W+:MASK_W] <= wdata_i[u*MASK_W+:MASK_W];
      end else if (re_i) rdata_o <= mem[addr_i];
`ifndef SYNTHESIS
`ifndef NO_ZERO_INIT
    if (ZERO_INIT) begin : G_INIT
      initial for (int i = 0; i < ROWS; i++) mem[i] = '0;
    end
`endif
`endif
  end
endmodule
