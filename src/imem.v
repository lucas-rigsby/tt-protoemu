// imem.v: instruction memory, 4 banks of 64 x 32 (R3, docs/microarch.md §2).
//
// Each bank is imem_bank.v: two RM_IHPSG13_1P_64x16_c2 macros, or the
// flip-flop build option (FLOP = 1) with the same timing. The banks are
// separate instances (u_bank0..3), not a generate loop, so the macros get
// plain hierarchical names for placement (u_imem.u_bank0.g_sram.u_lo). A bank
// has one port, used by exactly one party at each clock edge:
//   - the host, when it writes or reads a word of that bank (imem port), else
//   - the bank's owner engine (IMEM_MAP), reading its fetch address, the pc it
//     will have in the next cycle.
// The read is registered, so dout[b] during cycle k is the word the bank read
// at the edge that started cycle k. For an engine that owns the bank of its
// pc, that is IMEM[pc] (the invariant of docs/microarch.md §3), unless the
// host took the port at that edge; core.v then drops fetch_ok (bank_busy).
//
// map_n is the IMEM_MAP that holds after the edge, so a map write and the
// first fetch under the new map line up.
// A host read returns its word on dout[b] in the cycle after the strobe.
`default_nettype none

module imem #(
    parameter FLOP = 0
) (
    input  wire         clk,
    input  wire [7:0]   map_n,          // IMEM_MAP after this edge
    input  wire [31:0]  faddr,          // engine e fetch address = faddr[8e +: 8]
    input  wire         h_we,
    input  wire         h_re,
    input  wire [7:0]   h_addr,
    input  wire [31:0]  h_wdata,
    output wire [127:0] dout            // bank b read data = dout[32b +: 32]
);
    // bank b: the host when it accesses that bank, else its owner engine's fetch
    // address. Every input is a function argument: a continuous assignment
    // re-evaluates a function call only when its arguments change.
    /* verilator lint_off UNUSEDSIGNAL */      // fa[7:6]: the bank, which fetch_ok checks
    function [5:0] baddr(input [1:0] b, input [7:0] map, input [31:0] fas,
                         input hsel, input [7:0] ha);
        reg [1:0] own;
        reg [7:0] fa;
        begin
            own = map[2*b +: 2];
            fa  = fas[8*own +: 8];
            baddr = (hsel && ha[7:6] == b) ? ha[5:0] : fa[5:0];
        end
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */
    wire       hsel = h_we || h_re;
    wire [3:0] bwe  = h_we ? (4'd1 << h_addr[7:6]) : 4'd0;

    imem_bank #(.FLOP(FLOP)) u_bank0 (.clk(clk), .we(bwe[0]), .addr(baddr(2'd0, map_n, faddr, hsel, h_addr)), .wdata(h_wdata), .q(dout[31:0]));
    imem_bank #(.FLOP(FLOP)) u_bank1 (.clk(clk), .we(bwe[1]), .addr(baddr(2'd1, map_n, faddr, hsel, h_addr)), .wdata(h_wdata), .q(dout[63:32]));
    imem_bank #(.FLOP(FLOP)) u_bank2 (.clk(clk), .we(bwe[2]), .addr(baddr(2'd2, map_n, faddr, hsel, h_addr)), .wdata(h_wdata), .q(dout[95:64]));
    imem_bank #(.FLOP(FLOP)) u_bank3 (.clk(clk), .we(bwe[3]), .addr(baddr(2'd3, map_n, faddr, hsel, h_addr)), .wdata(h_wdata), .q(dout[127:96]));
endmodule

`default_nettype wire
