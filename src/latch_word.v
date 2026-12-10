// W-bit word in latches. d_q is a flop loaded every edge with the write data;
// the gate opens only in the clk-high half after the write edge, so q shows the
// new word in the same cycle a flop would.
`default_nettype none
module latch_word #(parameter W = 32, parameter [W-1:0] RV = 0, parameter HASRST = 1)
    (input wire clk, input wire rst_n, input wire we, input wire [W-1:0] d_q, output wire [W-1:0] q);
    wire g;
    clk_gate u_g (.clk(clk), .en(we), .gclk(g));
`ifdef SIM
    reg [W-1:0] m;
    generate if (HASRST) begin : g_rst
        always @* if (!rst_n) m = {W{1'b0}}; else if (g) m = d_q ^ RV;
    end else begin : g_norst
        always @* if (g) m = d_q ^ RV;
    end endgenerate
`else
    // library latches (active-high gate), so no latch is inferred
    wire [W-1:0] m;
    wire [W-1:0] d = d_q ^ RV;
    wire         rb = HASRST ? rst_n : 1'b1;
    genvar i;
    generate for (i = 0; i < W; i = i + 1) begin : g_bit
        sg13cmos5l_dlhrq_1 u_l (.GATE(g), .D(d[i]), .RESET_B(rb), .Q(m[i]));
    end endgenerate
`endif
    assign q = m ^ RV;       // bits that reset to 1 are stored inverted
endmodule
`default_nettype wire
