// dmem.v: data memory, 2 banks of 512 x 32 (R36, docs/microarch.md §2).
//
// Each bank is dmem_bank.v: one RM_IHPSG13_1P_512x32_c2_bm_bist macro, or the
// flip-flop build option (FLOP = 1) with the same timing. The banks are separate
// instances (u_bank0, u_bank1) so the macros get plain hierarchical names. A bank has one port, used by
// exactly one party at each clock edge, in this order:
//   - the host, when it writes or reads a word of that bank (R7 allows it only
//     while the bank's owner engine is disabled);
//   - the bank's owner engine (DMEM_MAP), writing a pushed word at its DPTR;
//   - else that engine reading its next DPTR.
// The read is registered, so dout[b] during cycle k is the word read at the
// edge that started cycle k. An engine pulls DMEM[DPTR] only when that read
// happened: not in the cycle after its own push or DPTR write (DMEM_FRESH) and
// not after a host access to the bank (dmem_busy). Those are the ISA's rules
// (isa.md, R36), so the macro needs no bypass.
//
// map_n is the DMEM_MAP that holds after the edge.
// A host read returns its word on dout[b] in the cycle after the strobe.
`default_nettype none

module dmem #(
    parameter FLOP = 0
) (
    input  wire        clk,
    input  wire [3:0]  map_n,           // DMEM_MAP after this edge
    input  wire [3:0]  e_we,            // engine e writes e_wd at e_waddr
    input  wire [39:0] e_waddr,         // engine e: [10e +: 10] = its DPTR
    input  wire [127:0] e_wdata,
    input  wire [39:0] e_raddr,         // engine e: its DPTR in the next cycle
    input  wire        h_we,
    input  wire        h_re,
    input  wire [9:0]  h_addr,
    input  wire [31:0] h_wdata,
    output wire [63:0] dout             // bank b read data = dout[32b +: 32]
);
    // bank b: the host when it accesses that bank, else its owner engine's push
    // write at DPTR, else that engine's next DPTR. Every input is a function
    // argument: a continuous assignment re-evaluates a function call only when
    // its arguments change.
    wire hsel = h_we || h_re;
    /* verilator lint_off UNUSEDSIGNAL */      // address bits the bank select already used
    function [8:0] baddr(input b, input [3:0] map, input hs, input [9:0] ha,
                         input [3:0] we, input [39:0] was, input [39:0] ras);
        reg [1:0] own;
        reg [9:0] wa, ra;
        begin
            own = map[2*b +: 2];
            wa  = was[10*own +: 10];
            ra  = ras[10*own +: 10];
            if (hs && ha[9] == b)              baddr = ha[8:0];
            else if (we[own] && wa[9] == b)    baddr = wa[8:0];
            else                               baddr = ra[8:0];
        end
    endfunction
    function bwe(input b, input [3:0] map, input hs, input hw, input [9:0] ha,
                 input [3:0] we, input [39:0] was);
        reg [1:0] own;
        reg [9:0] wa;
        begin
            own = map[2*b +: 2];
            wa  = was[10*own +: 10];
            if (hs && ha[9] == b) bwe = hw;
            else                  bwe = we[own] && wa[9] == b;
        end
    endfunction
    function [31:0] bdin(input b, input [3:0] map, input hs, input [9:0] ha,
                         input [31:0] hd, input [127:0] wds);
        bdin = (hs && ha[9] == b) ? hd : wds[32*map[2*b +: 2] +: 32];
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */

    dmem_bank #(.FLOP(FLOP)) u_bank0 (.clk(clk), .we(bwe(1'b0, map_n, hsel, h_we, h_addr, e_we, e_waddr)), .addr(baddr(1'b0, map_n, hsel, h_addr, e_we, e_waddr, e_raddr)), .wdata(bdin(1'b0, map_n, hsel, h_addr, h_wdata, e_wdata)), .q(dout[31:0]));
    dmem_bank #(.FLOP(FLOP)) u_bank1 (.clk(clk), .we(bwe(1'b1, map_n, hsel, h_we, h_addr, e_we, e_waddr)), .addr(baddr(1'b1, map_n, hsel, h_addr, e_we, e_waddr, e_raddr)), .wdata(bdin(1'b1, map_n, hsel, h_addr, h_wdata, e_wdata)), .q(dout[63:32]));
endmodule

`default_nettype wire
