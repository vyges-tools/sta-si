module ex ( ca, cb, din, y, z );
input ca, cb, din; output y, z; wire q1, n1, q2, n2, k1, cbi;
INV c1 ( .A(cb), .Y(k1) );
INV c2 ( .A(k1), .Y(cbi) );
DFF r1 ( .CK(ca), .D(din), .Q(q1) );
INV g1 ( .A(q1), .Y(n1) );
DFF r2 ( .CK(cbi), .D(n1), .Q(q2) );
INV g2 ( .A(q2), .Y(n2) );
DFF r3 ( .CK(cbi), .D(n2), .Q(y) );
INV g3 ( .A(q1), .Y(z) );
endmodule
