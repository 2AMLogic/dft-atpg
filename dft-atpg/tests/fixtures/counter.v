// A 3-bit counter with a count enable, mapped to gate-level cells.
//
// Provenance: original construction. A ripple-carry incrementer written by
// hand: with c0 = en, bit i takes d_i = q_i XOR c_i and passes on
// c_(i+1) = q_i AND c_i. No expected values are stored; tests/cli.rs
// compares the command with the library and replays its bench under Icarus
// Verilog.
module counter (clk, en, q0, q1, q2);
  input clk, en;
  output q0, q1, q2;
  wire d0, d1, d2, c1, c2;

  \$_XOR_ x0 (.A(q0), .B(en), .Y(d0));
  \$_AND_ a0 (.A(q0), .B(en), .Y(c1));
  \$_XOR_ x1 (.A(q1), .B(c1), .Y(d1));
  \$_AND_ a1 (.A(q1), .B(c1), .Y(c2));
  \$_XOR_ x2 (.A(q2), .B(c2), .Y(d2));

  \$_DFF_P_ bit0 (.C(clk), .D(d0), .Q(q0));
  \$_DFF_P_ bit1 (.C(clk), .D(d1), .Q(q1));
  \$_DFF_P_ bit2 (.C(clk), .D(d2), .Q(q2));
endmodule
