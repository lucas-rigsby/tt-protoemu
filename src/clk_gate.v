// clk_gate.v: latch-based clock gate (IHP lgcp cell; behavioral in simulation).
`default_nettype none
module clk_gate (input wire clk, input wire en, output wire gclk);
`ifdef SIM
    reg q;
    always @(clk or en) if (!clk) q = en;
    assign gclk = clk & q;
`else
    sg13cmos5l_lgcp_1 u (.CLK(clk), .GATE(en), .GCLK(gclk));
`endif
endmodule
`default_nettype wire
