// pe_fifo.v: one engine's TX and RX FIFOs sharing 8 x 32-bit storage (R4, P3).
//
// Split (join = 00): TX uses slots 0-3, RX uses slots 4-7, 4 deep each.
// FJOIN_TX (join = 01): TX is 8 deep over all slots; RX has depth 0 (full and empty).
// FJOIN_RX (join = 10): RX is 8 deep; TX has depth 0.  join = 11 is illegal (R7).
// A change of `join` resets both FIFOs' pointers (R7 makes a change with data
// in the FIFOs illegal, so nothing observable is lost).
//
// Each FIFO has exactly one writer and one reader (microarch section 6). A push
// to a full FIFO or a pop of an empty one is ignored here; the callers check
// full/empty first and raise TXOVF/RXUNF/RXOVF themselves (R4). Head data is
// combinational from storage (microarch: the pop happens at the clock edge).
`default_nettype none

module pe_fifo #(
    parameter integer WIDTH = 32     // formal runs WIDTH = 2: control never looks at the data
) (
    input  wire        clk,
    input  wire        rst_n,          // synchronous, active low (R1: FIFOs empty)
    input  wire [1:0]  join_mode,      // {FJOIN_RX, FJOIN_TX} from SHIFTCTRL
    // TX FIFO: host or chained engine pushes, this engine pulls
    input  wire        tx_push,
    input  wire [WIDTH-1:0] tx_wdata,
    input  wire        tx_pop,
    output wire [WIDTH-1:0] tx_head,
    output wire [3:0]  tx_level,
    output wire        tx_full,
    output wire        tx_empty,
    // RX FIFO: this engine pushes, host pops
    input  wire        rx_push,
    input  wire [WIDTH-1:0] rx_wdata,
    input  wire        rx_pop,
    output wire [WIDTH-1:0] rx_head,
    output wire [3:0]  rx_level,
    output wire        rx_full,
    output wire        rx_empty
);
    wire [WIDTH-1:0] mem [0:7];

    // depth and base slot of each FIFO for the current join mode
    wire       join_tx = join_mode[0];
    wire       join_rx = join_mode[1] & ~join_mode[0];
    wire [3:0] tx_depth = join_tx ? 4'd8 : (join_rx ? 4'd0 : 4'd4);
    wire [3:0] rx_depth = join_rx ? 4'd8 : (join_tx ? 4'd0 : 4'd4);
    wire [2:0] rx_base  = join_rx ? 3'd0 : 3'd4;

    reg [2:0] tx_rd, rx_rd;
    reg [3:0] tx_cnt, rx_cnt;
    reg [1:0] join_q;

    assign tx_level = tx_cnt;
    assign rx_level = rx_cnt;
    assign tx_full  = tx_cnt >= tx_depth;
    assign rx_full  = rx_cnt >= rx_depth;
    assign tx_empty = tx_cnt == 4'd0;
    assign rx_empty = rx_cnt == 4'd0;

    // slot index = base + (pointer mod depth); depth is 4 or 8, so the modulo is a mask
    function [2:0] slot(input [2:0] base, input [2:0] ptr, input [3:0] depth);
        slot = (depth == 4'd8) ? ptr : (base | {1'b0, ptr[1:0]});
    endfunction

    wire [2:0] tx_wr = tx_rd + tx_cnt[2:0];
    wire [2:0] rx_wr = rx_rd + rx_cnt[2:0];

    assign tx_head = mem[slot(3'd0, tx_rd, tx_depth)];
    assign rx_head = mem[slot(rx_base, rx_rd, rx_depth)];

    wire tx_do_push = tx_push & ~tx_full;
    wire tx_do_pop  = tx_pop & ~tx_empty;
    wire rx_do_push = rx_push & ~rx_full;
    wire rx_do_pop  = rx_pop & ~rx_empty;

    wire [2:0] tx_ws = slot(3'd0, tx_wr, tx_depth);
    wire [2:0] rx_ws = slot(rx_base, rx_wr, rx_depth);
    reg [WIDTH-1:0] lo_q, hi_q;                 // write data for slots 0-3, 4-7
    always @(posedge clk) begin
        lo_q <= join_rx ? rx_wdata : tx_wdata;
        hi_q <= join_tx ? tx_wdata : rx_wdata;
    end
    genvar g;
    generate for (g = 0; g < 8; g = g + 1) begin : g_w
        wire we = (tx_do_push && tx_ws == g) || (rx_do_push && rx_ws == g);
        latch_word #(.W(WIDTH), .HASRST(0)) u (.clk(clk), .rst_n(rst_n), .we(we),
            .d_q(g < 4 ? lo_q : hi_q), .q(mem[g]));
    end endgenerate

    always @(posedge clk) begin
        if (!rst_n || join_mode != join_q) begin
            tx_rd <= 3'd0; tx_cnt <= 4'd0;
            rx_rd <= 3'd0; rx_cnt <= 4'd0;
            join_q <= join_mode;
        end else begin
            if (tx_do_pop) tx_rd <= tx_rd + 3'd1;
            tx_cnt <= tx_cnt + {3'd0, tx_do_push} - {3'd0, tx_do_pop};
            if (rx_do_pop) rx_rd <= rx_rd + 3'd1;
            rx_cnt <= rx_cnt + {3'd0, rx_do_push} - {3'd0, rx_do_pop};
        end
    end
endmodule
