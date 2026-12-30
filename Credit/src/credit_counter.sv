`timescale 1ns / 100ps

// Producer-side credit count: every credit adds, every put spends one.
// Contract: cnt + credit - put never exceeds MAX, so a consumer may return a slot's credit in the cycle of the put that fills it.
module credit_counter #(parameter int MAX = 32, parameter int CRW = 1) (
    input  logic clk_i, rstn_i,
    input  logic           put_i,
    input  logic [CRW-1:0] credit_i,
    output logic           has_credit_o,
    output logic [$clog2(MAX + 1)-1:0] count_o
);
  localparam int CW = $clog2(MAX + 1);
  logic [CW-1:0] cnt;

  if (MAX < 1) begin : G_BAD_MAX  // a counter that can never hold a credit
    $fatal(1, "credit_counter: MAX %0d must be at least 1", MAX);
  end else if (CRW > CW) begin : G_BAD_CRW  // the credit's high bits would be dropped silently
    $fatal(1, "credit_counter: CRW %0d is wider than the count's %0d bits (MAX %0d)", CRW, CW, MAX);
  end
  // The put is often its producer's last decision, so it only picks between next counts found from the count: with one-bit credits the steps up
  // and down are written as bit flips (a bit flips when all below it are 1, or 0), which synthesis cannot fold back into one adder behind the put.
  if (CRW == 1) begin : G_STEP
    logic [CW-1:0] up, dn;
    always_comb
      for (int i = 0; i < CW; i++) begin
        automatic logic ones = 1'b1, zeros = 1'b1;
        for (int j = 0; j < i; j++) begin
          ones  &= cnt[j];
          zeros &= !cnt[j];
        end
        up[i] = cnt[i] ^ ones;
        dn[i] = cnt[i] ^ zeros;
      end
    logic some;  // cnt != 0 as a register: has_credit_o heads the producer's decision, with no compare ahead of it
    always_ff @(posedge clk_i or negedge rstn_i)
      if (!rstn_i) begin
        cnt  <= '0;
        some <= 1'b0;
      end else begin
        cnt  <= put_i ? (credit_i[0] ? cnt : dn) : (credit_i[0] ? up : cnt);
        some <= put_i ? (credit_i[0] ? some : cnt != CW'(1)) : (credit_i[0] || some);
      end
    assign has_credit_o = some;
`ifndef SYNTHESIS
    a_some: assert property (@(posedge clk_i) disable iff (!rstn_i) some == (cnt != 0))
      else $error("credit_counter: a_some: has_credit_o is %b with a count of %0d", some, cnt);
`endif
  end else begin : G_ADD
    always_ff @(posedge clk_i or negedge rstn_i)
      if (!rstn_i) cnt <= '0;
      else cnt <= cnt + CW'(credit_i) - CW'(put_i);
    assign has_credit_o = cnt != 0;
  end
  assign count_o = cnt;
`ifndef SYNTHESIS
  a_no_underflow: assert property (@(posedge clk_i) disable iff (!rstn_i) put_i |-> cnt != 0)
    else $error("credit_counter: put without a credit");
  a_no_overflow: assert property (@(posedge clk_i) disable iff (!rstn_i) int'(cnt) + int'(credit_i) - int'(put_i) <= MAX)
    else $error("credit_counter: more credits than MAX");
`endif
endmodule
