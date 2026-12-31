// slot_sched.v: which engine is in which stage of the shared datapath, and when
// a host write to engine state lands.
//
// Normal mode: engine e commits (stage 2) when CYCLE[1:0] = e. Fast mode: engines
// 0 and 1 commit when CYCLE[0] = e, and engines 2 and 3 are parked. The mode
// changes only as CYCLE[1:0] goes to 0, where both ring orders agree. The host
// changes it with every engine disabled.
//
// A host write to engine state (w_tgt = engines it reaches) lands in each
// engine's stage 2: this clk (now), or held in core.v's wd_q/wa_q until then
// (late). Writes are at least 4 clks apart. Parked engines drop theirs.
`default_nettype none
module slot_sched #(
    parameter SLOT2_RV = 0               // reset value of fast mode (tests only)
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [1:0] ph,                // CYCLE[1:0]
    input  wire       mode_we,           // host write of the mode bit
    input  wire       mode_d,
    input  wire [3:0] w_tgt,
    output reg        slot2,             // fast mode is on
    output reg        slot2_req,         // what the host asked for (readback)
    output wire [1:0] e1,                // engine in stage 1
    output wire [1:0] e2,                // engine in stage 2
    output wire       now,
    output wire       late,
    output wire [7:0] places             // ring place of engine e: 0 r, 1 a, 2 c, 3 b
);
    reg [3:0] pend;
    assign e2   = slot2 ? {1'b0, ph[0]}  : ph;
    assign e1   = slot2 ? {1'b0, ~ph[0]} : ph + 2'd1;
    assign now  = w_tgt[e2];
    assign late = pend[e2];
    genvar e;
    generate for (e = 0; e < 4; e = e + 1) begin : g_pl
        localparam [1:0] E = e;
        assign places[2*e +: 2] = slot2 ? {E[1], E[1] ? E[0] : E[0] ^ ph[0]} : E - ph;
    end endgenerate

    always @(posedge clk) begin
        if (!rst_n) begin
            slot2 <= SLOT2_RV != 0; slot2_req <= SLOT2_RV != 0; pend <= 4'd0;
        end else begin
            if (mode_we)     slot2_req <= mode_d;
            if (ph == 2'd3)  slot2     <= slot2_req;
            pend <= (pend | w_tgt) & ~(4'd1 << e2) & {{2{!slot2}}, 2'b11};
        end
    end
endmodule
`default_nettype wire
