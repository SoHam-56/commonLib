`timescale 1ns / 100ps

// fifo_1w1r_fwft_credit and fifo_1w1r_rdlat2_peek against a queue: random writes and pops, slow and fast phases so both run empty and full.
// Checked every cycle: word order, the count, and the circular FIFO's read latency (data_o two cycles after the read pointer, next_o one).
// FAULT 1 ignores the credits and overfills the credit FIFO, where a_fifo_room must fire.
module TB_fifo;
  parameter int WIDTH = 32, DEPTH = 16, ITEMS = 20000, FAULT = 0;
  localparam int AL = $clog2(DEPTH);
  localparam int CD = DEPTH - 1;  // the credit FIFO's depth: need not be a power of two
  localparam int CAW = (CD > 1) ? $clog2(CD) : 1;
  localparam int GMAX = 8, GCRW = 1;

  logic clk = 0, rstn = 0;
  always #5 clk = ~clk;
  int errs = 0;
  int phase = 0;  // 0 even, 1 writes faster, 2 pops faster
  task automatic fail(input string s);
    if (errs < 10) $display("[FAIL] %0t %s", $time, s);
    errs++;
  endtask
  function automatic logic go(input int p);  // p of 8
    return ($urandom_range(7) < p);
  endfunction
  function automatic logic [WIDTH-1:0] word();
    return WIDTH'({$urandom(), $urandom()});
  endfunction

  // ── fifo_1w1r_fwft_credit ──
  credit_link_if #(.DATA_W(WIDTH), .CRW(1)) ci ();
  credit_link_if #(.DATA_W(WIDTH), .CRW(GCRW)) co ();
  logic [CAW:0] c_count;
  fifo_1w1r_fwft_credit #(.DATA_WIDTH(WIDTH), .FIFO_DEPTH(CD), .OUT_MAX(GMAX), .OUT_CRW(GCRW)) CF (.clk_i(clk), .rstn_i(rstn), .in(ci), .out(co), .count_o(c_count));
  logic [WIDTH-1:0] cq[$];
  logic c_put, c_cr;
  logic [WIDTH-1:0] c_data;
  int c_have, c_granted, c_sent, c_got, c_full, c_empty;
  assign ci.put = c_put;
  assign ci.data = c_data;
  assign co.credit = c_cr;
  always @(posedge clk)
    if (rstn) begin
      if (int'(c_count) != cq.size()) fail($sformatf("credit FIFO count %0d, queue %0d", c_count, cq.size()));
      if (c_count == 0) c_empty++;
      if (int'(c_count) == CD) c_full++;
      if (co.put) begin
        if (cq.size() == 0) fail("credit FIFO put a word it does not hold");
        else if (co.data !== cq[0]) fail($sformatf("credit FIFO word %0d: %h, want %h", c_got, co.data, cq[0]));
        if (cq.size() != 0) void'(cq.pop_front());
        c_got++;
        c_granted--;
        if (c_granted < 0) fail("credit FIFO put without a credit");
      end
      if (ci.put) begin cq.push_back(ci.data); c_sent++; c_have--; end
      if (ci.credit) c_have++;
      if (co.credit != 0) c_granted++;
    end
  always @(negedge clk)
    if (rstn) begin
      c_put  <= (FAULT != 0) ? 1'b1 : (c_have > 0 && c_sent < ITEMS && go(phase == 2 ? 2 : 6));
      c_data <= word();
      c_cr   <= (FAULT == 0) && (c_granted < GMAX) && go(phase == 1 ? 2 : 6);
    end

  // ── fifo_1w1r_rdlat2_peek ──
  logic f_we, f_re, f_valid;
  logic [WIDTH-1:0] f_di, f_do, f_nx;
  logic [AL:0] f_count;
  fifo_1w1r_rdlat2_peek #(.DATA_WIDTH(WIDTH), .ADDR_LINES(AL)) RF (.clk_i(clk), .rstn_i(rstn), .wr_en_i(f_we), .rd_en_i(f_re), .data_i(f_di), .valid_o(f_valid), .count_o(f_count),
                                                                  .data_o(f_do), .next_o(f_nx));
  logic [WIDTH-1:0] fq[$];
  logic [WIDTH-1:0] h1, h2;  // the head one and two cycles ago
  logic v1, v2;
  int f_wr, f_rd, f_full, f_empty, f_both;
  always @(posedge clk)
    if (!rstn) begin v1 = 0; v2 = 0; end
    else begin
      automatic logic rd, wr;
      if (int'(f_count) != fq.size()) fail($sformatf("circular FIFO count %0d, queue %0d", f_count, fq.size()));
      if (f_valid !== (fq.size() != 0)) fail($sformatf("circular FIFO valid_o %b, queue %0d", f_valid, fq.size()));
      if (v1 && f_nx !== h1) fail($sformatf("circular FIFO next_o %h, the head a cycle ago %h", f_nx, h1));
      if (v2 && f_do !== h2) fail($sformatf("circular FIFO data_o %h, the head two cycles ago %h", f_do, h2));
      h2 = h1; v2 = v1;
      v1 = (fq.size() != 0);
      if (v1) h1 = fq[0];
      rd = f_re && fq.size() != 0;
      wr = f_we && (fq.size() < DEPTH || rd);
      if (fq.size() == DEPTH) begin f_full++; if (rd && f_we) f_both++; end
      if (fq.size() == 0) f_empty++;
      if (rd) begin void'(fq.pop_front()); f_rd++; end
      if (wr) begin fq.push_back(f_di); f_wr++; end
    end
  always @(negedge clk)
    if (rstn) begin  // writes while full and pops while empty are driven too: the FIFO must ignore them
      f_we <= go(phase == 2 ? 2 : 6);
      f_re <= go(phase == 1 ? 2 : 6);
      f_di <= word();
    end

  initial begin
    c_put = 0; c_cr = 0; c_data = '0; f_we = 0; f_re = 0; f_di = '0;
    c_have = 0; c_granted = 0; c_sent = 0; c_got = 0; c_full = 0; c_empty = 0;
    f_wr = 0; f_rd = 0; f_full = 0; f_empty = 0; f_both = 0;
    repeat (4) @(negedge clk);
    rstn = 1;
    if (FAULT != 0) repeat (4 * DEPTH) @(posedge clk);
    else
      for (int k = 0; k < 40 * ITEMS && c_got < ITEMS; k++) begin
        @(posedge clk);
        if (k % (8 * DEPTH) == 0) phase = (phase + 1) % 3;
      end
    if (FAULT == 0 && (c_got != ITEMS || c_full == 0 || c_empty == 0 || f_full == 0 || f_empty == 0 || f_both == 0)) fail("a corner was never reached");
    $display("FIFO credit WIDTH=%0d DEPTH=%0d: %0d words, full %0d and empty %0d cycles", WIDTH, CD, c_got, c_full, c_empty);
    $display("FIFO circular WIDTH=%0d DEPTH=%0d: %0d written, %0d read, full %0d and empty %0d cycles, write beside a pop while full %0d", WIDTH, DEPTH, f_wr, f_rd, f_full,
             f_empty, f_both);
    $display("%s", errs == 0 ? "RESULT: PASSED" : "RESULT: FAILED");
    $finish;
  end
endmodule
