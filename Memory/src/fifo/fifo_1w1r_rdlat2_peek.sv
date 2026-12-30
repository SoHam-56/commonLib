`timescale 1ns / 100ps

// Circular FIFO of 2^ADDR_LINES words: order holds under any mix of writes and pops. The read data follows the read pointer by two cycles
// (a registered memory read, then an output register), and next_o shows that word one cycle earlier.
module fifo_1w1r_rdlat2_peek #(
    parameter int DATA_WIDTH = 32,
    parameter int ADDR_LINES = 5
) (
    input  logic                  clk_i,
    input  logic                  rstn_i,
    input  logic                  wr_en_i,  // a write while full is taken only beside a pop
    input  logic                  rd_en_i,  // a pop while empty is ignored
    input  logic [DATA_WIDTH-1:0] data_i,
    output logic                  valid_o,  // a word is held (count_o != 0), from a register: the pop's decision needs no compare
    output logic [  ADDR_LINES:0] count_o,
    output logic [DATA_WIDTH-1:0] data_o,   // the word at the read pointer two cycles earlier
    output logic [DATA_WIDTH-1:0] next_o    // the word data_o shows at the next cycle
);
  localparam int DEPTH = 1 << ADDR_LINES;

  logic [DATA_WIDTH-1:0] mem[DEPTH];
  logic [ADDR_LINES-1:0] wp, rp;
  logic [ADDR_LINES:0] cnt;
  logic [DATA_WIDTH-1:0] ram_q, dout_q;
  logic wr, rd, some;
  // The write a cycle on, from registers (in_put_i -> the full check -> every slot's write enable would be one long
  // path); the read of the slot it lands in takes the registered word instead, so every word reaches ram_q on the same cycle as before.
  logic                  wr_q;
  logic                  head_q;  // that write is the head's: it found the FIFO empty, or left with one word that was popped beside it
  logic [ADDR_LINES-1:0] wp_q;
  logic [DATA_WIDTH-1:0] wd_q;

  assign rd      = rd_en_i && some;
  assign valid_o = some;
  assign wr      = wr_en_i && ((cnt != (ADDR_LINES + 1)'(DEPTH)) || rd);
  assign count_o = cnt;
  assign data_o  = dout_q;
  assign next_o  = ram_q;

  always_ff @(posedge clk_i or negedge rstn_i)
    if (!rstn_i) begin
      wr_q   <= 1'b0;
      head_q <= 1'b0;
    end else begin
      wr_q   <= wr;
      head_q <= wr && (rd ? cnt == (ADDR_LINES + 1)'(1) : !some);
    end
  always_ff @(posedge clk_i)
    if (wr) begin  // no reset: used only with wr_q
      wp_q <= wp;
      wd_q <= data_i;
    end

  // The pop is often its reader's last decision, so it only picks between next counts found from the count: the steps up and down are written as
  // bit flips (a bit flips when all below it are 1, or 0), which synthesis cannot fold back into one adder behind the pop.
  logic [ADDR_LINES:0] up, dn;
  always_comb
    for (int i = 0; i <= ADDR_LINES; i++) begin
      automatic logic ones = 1'b1, zeros = 1'b1;
      for (int j = 0; j < i; j++) begin
        ones  &= cnt[j];
        zeros &= !cnt[j];
      end
      up[i] = cnt[i] ^ ones;
      dn[i] = cnt[i] ^ zeros;
    end

  always_ff @(posedge clk_i or negedge rstn_i) begin
    if (!rstn_i) begin
      wp  <= '0;
      rp  <= '0;
      cnt <= '0;
      some <= 1'b0;
    end else begin
      if (wr) wp <= wp + 1'b1;
      if (rd) rp <= rp + 1'b1;
      cnt <= rd ? (wr ? cnt : dn) : (wr ? up : cnt);
      some <= wr || (rd ? cnt != (ADDR_LINES + 1)'(1) : some);
    end
  end

  // The memory's read port follows the head while a word is held, then an output register.
  always_ff @(posedge clk_i) begin
    if (wr_q) mem[wp_q] <= wd_q;
    // head_q is wr_q && wp_q == rp from a register (the compare in front of the word select was bf16 N8 T8's 0.878 ns at 0.8, wp_q -> ram_q).
    if (cnt != '0) ram_q <= head_q ? wd_q : mem[rp];
    dout_q <= ram_q;
  end

`ifndef SYNTHESIS
  // The words as the write-at-once FIFO held them: ram_q must be what it read whenever the FIFO holds a word.
  logic [DATA_WIDTH-1:0] ref_mem[DEPTH];
  logic [DATA_WIDTH-1:0] ref_ram;
  logic                  ref_v;
  always_ff @(posedge clk_i) begin
    if (wr) ref_mem[wp] <= data_i;
    if (cnt != '0) ref_ram <= ref_mem[rp];
    ref_v <= rstn_i && (cnt != '0);
  end
  a_head: assert property (@(posedge clk_i) disable iff (!rstn_i) head_q == (wr_q && wp_q == rp))
    else $error("fifo_1w1r_rdlat2_peek: a_head: head_q %b, write %b to %0d, head %0d", head_q, wr_q, wp_q, rp);
  a_valid: assert property (@(posedge clk_i) disable iff (!rstn_i) some == (cnt != '0))
    else $error("fifo_1w1r_rdlat2_peek: a_valid: valid_o is %b with %0d words held", some, cnt);
  a_ram_ref: assert property (@(posedge clk_i) disable iff (!rstn_i) ref_v |-> ram_q == ref_ram)
    else $error("fifo_1w1r_rdlat2_peek: a_ram_ref: the head read %h is not the write-at-once read %h", ram_q, ref_ram);
`endif
endmodule
