// rst_sync.v: reset synchronizer, asynchronous assert / synchronous deassert
// (R1, microarch section 5). rst_core_n falls as soon as rst_n falls (no clock
// needed) and rises on the second clk edge after rst_n rises.
`default_nettype none

module rst_sync (
    input  wire clk,
    input  wire rst_n,       // asynchronous, active low (pad)
    output wire rst_core_n   // active low, deasserts synchronously to clk
);
    (* async_reg = "true" *) reg s1;
    (* async_reg = "true" *) reg s2;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1 <= 1'b0;
            s2 <= 1'b0;
        end else begin
            s1 <= 1'b1;
            s2 <= s1;
        end
    end
    assign rst_core_n = s2;
endmodule
