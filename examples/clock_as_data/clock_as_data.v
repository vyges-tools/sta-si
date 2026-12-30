module top (slow_clk, fast_clk, d, q, r);
  input slow_clk, fast_clk, d;
  output q, r;
  wire n;
  DFF a (.CK(fast_clk), .D(slow_clk), .Q(n));
  DFF b (.CK(fast_clk), .D(n), .Q(q));
  DFF c (.CK(slow_clk), .D(d), .Q(r));
endmodule
