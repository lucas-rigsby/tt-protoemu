// dmem_bank.v: one DMEM bank, 512 x 32 (R36), for dmem.v. One
// RM_IHPSG13_1P_512x32_c2_bm_bist macro (bit mask all ones, BIST port tied
// off), or with FLOP = 1 a flip-flop array with the same timing: inputs sampled
// at the rising edge, registered read data that holds until the next access,
// and write-through (A_REN tied high).
`default_nettype none

module dmem_bank #(
    parameter FLOP = 0
) (
    input  wire        clk,
    input  wire        we,
    input  wire [8:0]  addr,
    input  wire [31:0] wdata,
    output wire [31:0] q
);
    generate if (FLOP) begin : g_ff
        reg [31:0] mem [0:511];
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
        RM_IHPSG13_1P_512x32_c2_bm_bist u_mem (.A_CLK(clk), .A_MEN(1'b1), .A_WEN(we),
            .A_REN(1'b1), .A_ADDR(addr), .A_DIN(wdata), .A_DLY(1'b1), .A_DOUT(q),
            .A_BM({32{1'b1}}),
            .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
            .A_BIST_REN(1'b0), .A_BIST_ADDR(9'd0), .A_BIST_DIN(32'd0), .A_BIST_BM(32'd0));
    end endgenerate
endmodule

`default_nettype wire
