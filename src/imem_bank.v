// imem_bank.v: one IMEM bank, 64 x 32 (R3), for imem.v. Two
// RM_IHPSG13_1P_64x16_c2 macros side by side (lo = bits 15:0, hi = bits 31:16),
// or with FLOP = 1 a flip-flop array with the same timing: inputs sampled at the
// rising edge, registered read data that holds until the next access, and
// write-through (the macros have A_REN tied high).
`default_nettype none

module imem_bank #(
    parameter FLOP = 0
) (
    input  wire        clk,
    input  wire        we,
    input  wire [5:0]  addr,
    input  wire [31:0] wdata,
    output wire [31:0] q
);
    generate if (FLOP) begin : g_ff
        reg [31:0] mem [0:63];
        reg [31:0] q_r;
        always @(posedge clk) begin
            if (we) begin
                mem[addr] <= wdata;
                q_r       <= wdata;
            end else
                q_r <= mem[addr];
        end
        assign q = q_r;
    end else begin : g_sram
        RM_IHPSG13_1P_64x16_c2 u_lo (.A_CLK(clk), .A_MEN(1'b1), .A_WEN(we), .A_REN(1'b1),
            .A_ADDR(addr), .A_DIN(wdata[15:0]), .A_DLY(1'b1), .A_DOUT(q[15:0]));
        RM_IHPSG13_1P_64x16_c2 u_hi (.A_CLK(clk), .A_MEN(1'b1), .A_WEN(we), .A_REN(1'b1),
            .A_ADDR(addr), .A_DIN(wdata[31:16]), .A_DLY(1'b1), .A_DOUT(q[31:16]));
    end endgenerate
endmodule

`default_nettype wire
