// core.v: everything inside the chip except the SPI host link and the pads
// (docs/microarch.md §1): 4 engines on 1 shared datapath, instruction and data memory, per-engine
// FIFOs, IRQ flags, the register file and GPIO.
//
// The host side is a set of one-cycle strobes (register, IMEM, DMEM, FIFO), the
// same transactions sw/iss/iss.py's System takes, so the core can run in
// lockstep with the reference model (R33). host_spi drives these strobes in the
// full chip.
//
// IMEM and DMEM are the SRAM macros (imem.v, dmem.v), or with FLOP_MEM = 1
// flip-flop arrays with the same registered-read timing (R3). Host reads of
// either memory return the word in the cycle after the strobe.
`default_nettype none

module core #(
    parameter FLOP_MEM = 0,              // 1: flip-flop IMEM/DMEM instead of SRAM macros
    parameter SLOT2_RV = 0               // reset value of fast mode (tests only)
) (
    input  wire        clk,
    input  wire        rst_n,            // synchronous, from rst_sync (R1)
    // ---- pads (raw, before the 2-flop synchronizer)
    input  wire [18:0] pad_in,           // GPIO0-7 = uio_in, GPIO14-18 = ui_in[7:3]
    output reg  [18:0] gpio_out,         // registered (R10, P2)
    output reg  [18:0] gpio_oe,
    output reg         host_irq,         // registered (R6)
    // ---- host register bus
    input  wire        reg_we,
    input  wire [7:0]  reg_addr,
    input  wire [31:0] reg_wdata,
    output reg  [31:0] reg_rdata,        // combinational
    // ---- host IMEM port (one cycle; takes the bank for that edge)
    input  wire        imem_we,
    input  wire        imem_re,
    input  wire [7:0]  imem_addr,
    input  wire [31:0] imem_wdata,
    output wire [31:0] imem_rdata,       // word of the read strobed last cycle
    // ---- host DMEM port
    input  wire        dmem_hwe,
    input  wire        dmem_hre,
    input  wire [9:0]  dmem_haddr,
    input  wire [31:0] dmem_hwdata,
    output wire [31:0] dmem_hrdata,      // word of the read strobed last cycle
    // ---- host FIFO ports
    input  wire        h_txpush,
    input  wire [1:0]  h_txpush_e,
    input  wire [31:0] h_txpush_data,
    input  wire        h_rxpop,
    input  wire        h_rxunf,          // RXUNF without a pop (host_spi, R2)
    input  wire [1:0]  h_rxpop_e,
    output wire [31:0] h_rxpop_data,     // head of the selected RX FIFO (0 if empty)
    output wire        h_rx_empty        // the selected RX FIFO is empty
);
    localparam N = 4;

    // ------------------------------------------------------------ global registers
    reg  [31:0] cycle;
    reg  [3:0]  txovf, rxunf, rxovf_q;
    reg  [7:0]  irq_flags, irq_mask;
    reg  [3:0]  rxie, txie;
    reg  [2:0]  gpio_own [0:18];
    reg  [7:0]  imem_map;
    reg  [3:0]  chain;
    reg         loopback;
    reg  [3:0]  dmem_map;
    reg  [18:0] sync1, sync2;
    reg  [3:0]  bank_busy;               // host used IMEM bank b last cycle
    reg  [1:0]  dmem_busy;               // host used DMEM bank b last cycle

    // per-engine config (regmap engine block)
    wire [31:0] c_clkdiv   [0:N-1];
    wire [31:0] c_execctrl [0:N-1];
    wire [31:0] c_shiftctl [0:N-1];
    wire [31:0] c_pinctrl  [0:N-1];
    wire [7:0]  c_crccfg   [0:N-1];
    wire [31:0] c_crcpoly  [0:N-1];
    wire [4:0]  c_stuffctl [0:N-1];
    wire [18:0] c_patmask  [0:N-1];                    // one bit per GPIO (regmap)
    wire [18:0] c_patval   [0:N-1];
    wire [23:0] c_period   [0:N-1];                    // R12: 16.8 fixed point

    // ------------------------------------------------------------ memories
    wire [127:0] ib_dout;                // IMEM bank b read data
    wire [63:0]  db_dout;                // DMEM bank b read data
    reg  [1:0]   ih_bank;                // bank of last cycle's host IMEM read
    reg          dh_bank;                // bank of last cycle's host DMEM read

    // ------------------------------------------------------------ host write decode
    wire        w_eng    = reg_we && reg_addr >= 8'h10 && reg_addr < 8'h50;
    wire [1:0]  w_e      = reg_addr[5:4] - 2'd1;          // (addr - 0x10) >> 4
    wire [3:0]  w_k      = reg_addr[3:0];

    // ------------------------------------------------------------ engines
    wire [7:0]  faddr    [0:N-1];
    wire        tx_pop   [0:N-1];
    wire        epush    [0:N-1];
    wire [31:0] epush_d  [0:N-1];
    wire [N-1:0] erxovf;
    wire [7:0]  eirq_set, eirq_clr;
    wire        edm_we   [0:N-1];
    wire [9:0]  edm_addr [0:N-1];       // write address
    wire [9:0]  edm_next [0:N-1];
    wire [31:0] edm_wd   [0:N-1];
    wire [18:0] pin_next [0:N-1];
    wire [18:0] oe_next  [0:N-1];
    wire [18:0] pin_q    [0:N-1];
    wire [18:0] oe_q     [0:N-1];
    wire        en_q     [0:N-1];
    // engine state words, by ring place: 0 = stage 2 (r), 1 = stage 1 (a), 2 = c, 3 = b
    wire [31:0] dx [0:N-1], dy [0:N-1], disr [0:N-1], dosr [0:N-1], ddl [0:N-1];
    wire [31:0] dstamp [0:N-1], dcrc [0:N-1], dstat [0:N-1];
    wire [18:0] dsnap [0:N-1];
    wire [9:0]  ddptr [0:N-1];
    wire [7:0]  dpc [0:N-1];
    reg  [31:0] mstamp [0:N-1];    // R35 match stamp, every clk for every engine
    reg  [N-1:0] mprev;
    wire [N-1:0] patt;             // R24: engine e's pattern matches
    wire [1:0]  downs [0:N-1];
    wire        pfull [0:N-1];
    wire [31:0] erd [0:N-1];       // engine e's word of the engine block at reg_addr[3:0]
    wire [31:0] est [0:N-1];       // slot's word of the engine block (PC, CRCVAL, DPTR)
    wire [31:0] edb [0:N-1];       // slot's word of the debug block at reg_addr[2:0]

    // FIFOs
    wire        tx_full  [0:N-1];
    wire        tx_empty [0:N-1];
    wire        rx_full  [0:N-1];
    wire        rx_empty [0:N-1];
    wire [3:0]  tx_level [0:N-1];
    wire [3:0]  rx_level [0:N-1];
    wire [31:0] tx_head  [0:N-1];
    wire [31:0] rx_head  [0:N-1];

    // Interleave: which engine is in which stage (slot_sched.v)
    wire       slot2, slot2_req, h_now, h_late;
    wire [1:0] e1, e2;
    wire [7:0] places;                    // ring place of each engine
    reg [31:0] cycle1;                    // CYCLE + 1

    // Host writes. Config latches open in the clk after the strobe, from wd_q. A
    // write to engine state waits there for the engine's stage 2, so writes are at
    // least 4 clks apart (the SPI link's are >= 32 SCKs apart).
    reg  [31:0] wd_q;
    reg  [7:0]  wa_q;
    wire [3:0]  w_tgt = !reg_we ? 4'd0 : reg_addr == 8'h00 ? 4'hF : w_eng ? 4'd1 << w_e : 4'd0;
    always @(posedge clk) if (reg_we) begin wd_q <= reg_wdata; wa_q <= reg_addr; end
    slot_sched #(.SLOT2_RV(SLOT2_RV)) u_sched (
        .clk(clk), .rst_n(rst_n), .ph(cycle[1:0]),
        .mode_we(reg_we && reg_addr == 8'h0A), .mode_d(reg_wdata[1]), .w_tgt(w_tgt),
        .slot2(slot2), .slot2_req(slot2_req), .e1(e1), .e2(e2), .now(h_now), .late(h_late), .places(places)
    );
    genvar e;
    generate for (e = 0; e < N; e = e + 1) begin : g_eng
        assign     downs[e] = {dmem_map[3:2] == e, dmem_map[1:0] == e};
        wire [1:0] nxt    = e + 1;
        // push target: own RX FIFO, or engine e+1's TX FIFO when chained (R25)
        assign     pfull[e] = chain[e] ? tx_full[nxt] : rx_full[e];
        wire       we_e   = w_eng && w_e == e;

        latch_word #(.W(32), .RV(32'h0001_0000)) u_c_clkdiv (.clk(clk), .rst_n(rst_n), .we(we_e && w_k == 4'd0), .d_q(wd_q[31:0] & 32'hFFFF_FF00), .q(c_clkdiv[e]));
        latch_word #(.W(32), .RV(32'h0000_FF00)) u_c_execctrl (.clk(clk), .rst_n(rst_n), .we(we_e && w_k == 4'd1), .d_q(wd_q[31:0] & 32'h7FFF_FFFF), .q(c_execctrl[e]));
        latch_word #(.W(32), .RV(32'h0000_000C)) u_c_shiftctl (.clk(clk), .rst_n(rst_n), .we(we_e && w_k == 4'd2), .d_q(wd_q[31:0] & 32'h000F_FFFF), .q(c_shiftctl[e]));
        latch_word #(.W(32), .RV(32'd0)) u_c_pinctrl (.clk(clk), .rst_n(rst_n), .we(we_e && w_k == 4'd3), .d_q(wd_q[31:0] & 32'h3FFF_FFFF), .q(c_pinctrl[e]));
        latch_word #(.W(8), .RV(8'd0)) u_c_crccfg (.clk(clk), .rst_n(rst_n), .we(we_e && w_k == 4'd6), .d_q(wd_q[7:0]), .q(c_crccfg[e]));
        latch_word #(.W(32), .RV(32'd0)) u_c_crcpoly (.clk(clk), .rst_n(rst_n), .we(we_e && w_k == 4'd7), .d_q(wd_q[31:0]), .q(c_crcpoly[e]));
        latch_word #(.W(5), .RV(5'd5)) u_c_stuffctl (.clk(clk), .rst_n(rst_n), .we(we_e && w_k == 4'd9), .d_q(wd_q[4:0]), .q(c_stuffctl[e]));
        latch_word #(.W(19), .RV(19'd0)) u_c_patmask (.clk(clk), .rst_n(rst_n), .we(we_e && w_k == 4'd10), .d_q(wd_q[18:0]), .q(c_patmask[e]));
        latch_word #(.W(19), .RV(19'd0)) u_c_patval (.clk(clk), .rst_n(rst_n), .we(we_e && w_k == 4'd11), .d_q(wd_q[18:0]), .q(c_patval[e]));
        latch_word #(.W(24), .RV(24'd0)) u_c_period (.clk(clk), .rst_n(rst_n), .we(we_e && w_k == 4'd12), .d_q(wd_q[23:0]), .q(c_period[e]));

        assign patt[e] = (sync2 & c_patmask[e]) == c_patval[e];
        always @(posedge clk) begin
            if (!rst_n) begin
                mstamp[e] <= 32'd0; mprev[e] <= 1'b0;
            end else if (en_q[e]) begin
                mprev[e] <= patt[e];
                if (patt[e] && !mprev[e]) mstamp[e] <= cycle;
            end
        end

        // FIFO pair (R4). TX write end: the host, or engine e-1 when chained.
        wire [1:0] prv    = e - 1;
        wire       ch_in  = chain[prv] && epush[prv];
        wire       h_push = h_txpush && h_txpush_e == e && !tx_full[e];
        wire       h_pop  = h_rxpop && h_rxpop_e == e && !rx_empty[e];
        wire       r_push = epush[e] && !chain[e];

        pe_fifo #(.WIDTH(32)) u_fifo (
            .clk(clk), .rst_n(rst_n), .join_mode(c_shiftctl[e][17:16]),
            .tx_push(h_push || ch_in), .tx_wdata(ch_in ? epush_d[prv] : h_txpush_data),
            .tx_pop(tx_pop[e]), .tx_head(tx_head[e]), .tx_level(tx_level[e]),
            .tx_full(tx_full[e]), .tx_empty(tx_empty[e]),
            .rx_push(r_push), .rx_wdata(epush_d[e]),
            .rx_pop(h_pop), .rx_head(rx_head[e]), .rx_level(rx_level[e]),
            .rx_full(rx_full[e]), .rx_empty(rx_empty[e])
        );

        // This engine's register words (read mux, first level). Each engine
        // slot selects its own word and only 32 bits per engine reach the final
        // 4:1, instead of every register of every engine meeting in one mux.
        reg [31:0] rk, rs, rd;
        always @* begin
            case (reg_addr[3:0])
            4'd0:  rk = c_clkdiv[e];
            4'd1:  rk = c_execctrl[e];
            4'd2:  rk = c_shiftctl[e];
            4'd3:  rk = c_pinctrl[e];
            4'd6:  rk = {24'd0, c_crccfg[e]};
            4'd7:  rk = c_crcpoly[e];
            4'd9:  rk = {27'd0, c_stuffctl[e]};
            4'd10: rk = {13'd0, c_patmask[e]};
            4'd11: rk = {13'd0, c_patval[e]};
            4'd12: rk = {8'd0, c_period[e]};
            4'd14: rk = mstamp[e];
            default: rk = 32'd0;
            endcase
            case (reg_addr[3:0])                      // state words of slot e
            4'd4:  rs = {24'd0, dpc[e]};
            4'd8:  rs = dcrc[e];
            4'd13: rs = {22'd0, ddptr[e]};
            default: rs = 32'd0;
            endcase
            case (reg_addr[2:0])
            3'd0: rd = dx[e];
            3'd1: rd = dy[e];
            3'd2: rd = disr[e];
            3'd3: rd = dosr[e];
            3'd4: rd = ddl[e];
            3'd5: rd = dstat[e];
            3'd6: rd = dstamp[e];
            default: rd = {13'd0, dsnap[e]};
            endcase
        end
        assign erd[e] = rk;
        assign est[e] = rs;
        assign edb[e] = rd;
    end endgenerate

    // ------------------------------------------------------------ the datapath
    generate if (1) begin : g_dp
        wire [7:0]  a_pc, b_pc, c_pc, r_pc, f_pc;
        wire [9:0]  a_dptr, b_dptr, c_dptr, r_dptr, f_dptr;
        wire [18:0] a_pin, a_oe, b_pin, b_oe, c_pin, c_oe, f_pin, f_oe, r_pin, r_oe;
        wire        a_en, b_en, c_en, r_en, pop, psh, ovf, dwe;
        wire [31:0] psh_d, dwd;
        wire [7:0]  iset, iclr;
        wire [1:0]  bank = a_pc[7:6];
        wire        fok  = (imem_map[2*bank +: 2] == e1) && !bank_busy[bank];

        // host write to the stage 2 engine: the held one, or this clk's
        wire [31:0] hd   = h_late ? wd_q : reg_wdata;
        wire [7:0]  ha   = h_late ? wa_q : reg_addr;
        wire        hw   = h_late || h_now;
        wire        hc   = hw && ha == 8'h00;
        wire        hb   = hw && ha != 8'h00;
        /* verilator lint_off UNUSEDSIGNAL */   // only bits 0, 4, 8, 12 are this engine's
        wire [15:0] hs   = hd[15:0] >> e2;
        /* verilator lint_on UNUSEDSIGNAL */

        // Stage 2 configuration. The select is e2 as a registered one-hot, ready at
        // the clk edge: the next e2 is always this clk's e1 (proved in formal/). Each
        // sel4 has its own copy, so that no copy drives more than 32 bits.
        wire [31:0] m_clkdiv, m_execctrl, m_shiftctl, m_pinctrl, m_crcpoly, m_misc;
        wire [27:0] m_period;
        sel4 #(32) u_m0 (.clk(clk), .rst_n(rst_n), .nxt(e1), .d({c_clkdiv[3],   c_clkdiv[2],   c_clkdiv[1],   c_clkdiv[0]}),   .q(m_clkdiv));
        sel4 #(32) u_m1 (.clk(clk), .rst_n(rst_n), .nxt(e1), .d({c_execctrl[3], c_execctrl[2], c_execctrl[1], c_execctrl[0]}), .q(m_execctrl));
        sel4 #(32) u_m2 (.clk(clk), .rst_n(rst_n), .nxt(e1), .d({c_shiftctl[3], c_shiftctl[2], c_shiftctl[1], c_shiftctl[0]}), .q(m_shiftctl));
        sel4 #(32) u_m3 (.clk(clk), .rst_n(rst_n), .nxt(e1), .d({c_pinctrl[3],  c_pinctrl[2],  c_pinctrl[1],  c_pinctrl[0]}),  .q(m_pinctrl));
        sel4 #(32) u_m4 (.clk(clk), .rst_n(rst_n), .nxt(e1), .d({c_crcpoly[3],  c_crcpoly[2],  c_crcpoly[1],  c_crcpoly[0]}),  .q(m_crcpoly));
        sel4 #(32) u_m5 (.clk(clk), .rst_n(rst_n), .nxt(e1), .d({c_patmask[3], c_stuffctl[3], c_crccfg[3], c_patmask[2], c_stuffctl[2], c_crccfg[2],
                                               c_patmask[1], c_stuffctl[1], c_crccfg[1], c_patmask[0], c_stuffctl[0], c_crccfg[0]}), .q(m_misc));
        sel4 #(28) u_m6 (.clk(clk), .rst_n(rst_n), .nxt(e1), .d({patt[3], pfull[3], downs[3], c_period[3], patt[2], pfull[2], downs[2], c_period[2],
                                               patt[1], pfull[1], downs[1], c_period[1], patt[0], pfull[0], downs[0], c_period[0]}), .q(m_period));

        engine #(.SLOT2_RV(SLOT2_RV)) u_eng (
            .slot2(slot2), .clk(clk), .rst_n(rst_n),
            .cfg1_execctrl(c_execctrl[e1]), .cfg1_shiftctrl(c_shiftctl[e1]),
            .cycle1(cycle1), .mstamp1(mstamp[e1]), .dmem_busy1(dmem_busy[a_dptr[9]]),
            .a_pc_o(a_pc), .a_dptr_o(a_dptr), .a_pin_o(a_pin), .a_oe_o(a_oe), .a_en_o(a_en),
            .a_x_o(dx[1]), .a_y_o(dy[1]), .a_isr_o(disr[1]), .a_osr_o(dosr[1]),
            .a_dl_o(ddl[1]), .a_stamp_o(dstamp[1]), .a_crc_o(dcrc[1]), .a_dbg_o(dstat[1]), .a_snap_o(dsnap[1]),
            .c_pc_o(c_pc), .c_dptr_o(c_dptr), .c_pin_o(c_pin), .c_oe_o(c_oe), .c_en_o(c_en),
            .c_x_o(dx[2]), .c_y_o(dy[2]), .c_isr_o(disr[2]), .c_osr_o(dosr[2]),
            .c_dl_o(ddl[2]), .c_stamp_o(dstamp[2]), .c_crc_o(dcrc[2]), .c_dbg_o(dstat[2]), .c_snap_o(dsnap[2]),
            .b_pc_o(b_pc), .b_dptr_o(b_dptr), .b_pin_o(b_pin), .b_oe_o(b_oe), .b_en_o(b_en),
            .b_x_o(dx[3]), .b_y_o(dy[3]), .b_isr_o(disr[3]), .b_osr_o(dosr[3]),
            .b_dl_o(ddl[3]), .b_stamp_o(dstamp[3]), .b_crc_o(dcrc[3]), .b_dbg_o(dstat[3]), .b_snap_o(dsnap[3]),
            .pattern_ok(m_period[27]),
            .cfg_clkdiv(m_clkdiv), .cfg_execctrl(m_execctrl),
            .cfg_shiftctrl(m_shiftctl), .cfg_pinctrl(m_pinctrl),
            .cfg_crccfg(m_misc[7:0]), .cfg_crcpoly(m_crcpoly),
            .cfg_stuffctrl(m_misc[12:8]), .cfg_patmask(m_misc[31:13]), .cfg_period(m_period[23:0]),
            .dmem_own(m_period[25:24]),
            .h_ctrl_we(hc), .h_en(hs[0]), .h_restart(hs[4]), .h_divsync(hs[8]), .h_step(hs[12]),
            .h_pc_we(hb && ha[3:0] == 4'd4), .h_pc(hd[7:0]),
            .h_instr_we(hb && ha[3:0] == 4'd5), .h_instr(hd),
            .h_crc_we(hb && ha[3:0] == 4'd8), .h_crc(hd),
            .h_dptr_we(hb && ha[3:0] == 4'd13), .h_dptr(hd[9:0]),
            .cycle(cycle), .gpio(sync2), .irq_flags(irq_flags),
            .pc_o(r_pc), .fetch_addr(f_pc), .instr(ib_dout[32*bank +: 32]), .fetch_ok(fok),
            .tx_empty(tx_empty[e1]), .tx_head(tx_head[e1]),
            .tx_level(tx_level[e1]), .rx_level(rx_level[e1]), .tx_pop(pop),
            .push_full(m_period[26]), .push(psh), .push_data(psh_d), .rxovf(ovf),
            .irq_set(iset), .irq_clr(iclr),
            .dmem_rdata(db_dout[32*a_dptr[9] +: 32]),
            .dmem_we(dwe), .dmem_addr(r_dptr), .dmem_next(f_dptr), .dmem_wdata(dwd),
            .pin_next(f_pin), .oe_next(f_oe), .pin_q(r_pin), .oe_q(r_oe),
            .enabled_o(r_en),
            .x_o(dx[0]), .y_o(dy[0]), .isr_o(disr[0]), .osr_o(dosr[0]), .dl_o(ddl[0]),
            .stamp_o(dstamp[0]), .crc_o(dcrc[0]),
            .snap_o(dsnap[0]), .dbgstat_o(dstat[0])
        );
        assign dpc[0] = r_pc;     assign dpc[1] = a_pc;     assign dpc[2] = c_pc;     assign dpc[3] = b_pc;
        assign ddptr[0] = r_dptr; assign ddptr[1] = a_dptr; assign ddptr[2] = c_dptr; assign ddptr[3] = b_dptr;

        // per-engine view: the stage 2 engine drives, the others hold
        for (e = 0; e < N; e = e + 1) begin : g_e
            wire [1:0] pl = places[2*e +: 2];
            wire       s2 = pl == 2'd0;
            assign faddr[e]    = s2 ? f_pc : dpc[pl];
            assign edm_next[e] = s2 ? f_dptr : ddptr[pl];
            assign edm_addr[e] = r_dptr;
            assign edm_wd[e]   = dwd;
            assign edm_we[e]   = s2 && dwe;
            assign pin_q[e]    = pl[1] ? (pl[0] ? b_pin : c_pin) : (pl[0] ? a_pin : r_pin);
            assign oe_q[e]     = pl[1] ? (pl[0] ? b_oe  : c_oe)  : (pl[0] ? a_oe  : r_oe);
            assign en_q[e]     = pl[1] ? (pl[0] ? b_en  : c_en)  : (pl[0] ? a_en  : r_en);
            assign pin_next[e] = s2 ? f_pin : pin_q[e];
            assign oe_next[e]  = s2 ? f_oe  : oe_q[e];
            assign tx_pop[e]   = s2 && pop;
            assign epush[e]    = s2 && psh;
            assign epush_d[e]  = psh_d;
            assign erxovf[e]   = s2 && ovf;
        end
        assign eirq_set = iset;
        assign eirq_clr = iclr;
    end endgenerate

    assign h_rxpop_data = rx_empty[h_rxpop_e] ? 32'd0 : rx_head[h_rxpop_e];
    assign h_rx_empty   = rx_empty[h_rxpop_e];
    assign imem_rdata   = ib_dout[32*ih_bank +: 32];
    assign dmem_hrdata  = db_dout[32*dh_bank +: 32];

    // A host read of a bank whose owner engine is enabled is R7-illegal; host_spi
    // still makes one when it fetches a word ahead past the end of a read. Such a
    // read is dropped, so it never takes the port from a running engine.
    wire       ird_ok = !en_q[imem_map[2*imem_addr[7:6] +: 2]];
    wire       drd_ok = !en_q[dmem_map[2*dmem_haddr[9] +: 2]];
    wire       imem_rd = imem_re && ird_ok;
    wire       dmem_rd = dmem_hre && drd_ok;

    // the memories see the maps that hold after this edge
    wire [7:0] imem_map_n = (reg_we && reg_addr == 8'h08) ? reg_wdata[7:0] : imem_map;
    wire [3:0] dmem_map_n = (reg_we && reg_addr == 8'h0B) ? reg_wdata[3:0] : dmem_map;

    imem #(.FLOP(FLOP_MEM)) u_imem (
        .clk(clk), .map_n(imem_map_n),
        .faddr({faddr[3], faddr[2], faddr[1], faddr[0]}),
        .h_we(imem_we), .h_re(imem_rd), .h_addr(imem_addr), .h_wdata(imem_wdata),
        .dout(ib_dout)
    );

    dmem #(.FLOP(FLOP_MEM)) u_dmem (
        .clk(clk), .map_n(dmem_map_n),
        .e_we({edm_we[3], edm_we[2], edm_we[1], edm_we[0]}),
        .e_waddr({edm_addr[3], edm_addr[2], edm_addr[1], edm_addr[0]}),
        .e_wdata({edm_wd[3], edm_wd[2], edm_wd[1], edm_wd[0]}),
        .e_raddr({edm_next[3], edm_next[2], edm_next[1], edm_next[0]}),
        .h_we(dmem_hwe), .h_re(dmem_rd), .h_addr(dmem_haddr), .h_wdata(dmem_hwdata),
        .dout(db_dout)
    );

    // ------------------------------------------------------------ combined engine effects
    reg [7:0]  set_all, clr_all;
    reg [3:0]  rxovf_set;
    reg [18:0] loop_pad, out_n, oe_n;
    integer i, k;
    integer ri;                   // loop indices of the clocked block (its own, so
                                  // synthesis never infers them as registers)
    always @* begin
        set_all = eirq_set; clr_all = eirq_clr;
        rxovf_set = erxovf;
        // R27 loopback: wired-AND of the registered engine pin state
        for (i = 0; i < 19; i = i + 1) begin
            loop_pad[i] = 1'b1;
            for (k = 0; k < N; k = k + 1)
                if (oe_q[k][i]) loop_pad[i] = loop_pad[i] & pin_q[k][i];
        end
        // R11 output flops: the owner engine's next pin state
        for (i = 0; i < 19; i = i + 1) begin
            out_n[i] = 1'b0; oe_n[i] = 1'b0;
            for (k = 0; k < N; k = k + 1)
                if (gpio_own[i] == k[2:0] + 3'd1) begin
                    out_n[i] = pin_next[k][i];
                    oe_n[i]  = oe_next[k][i];
                end
        end
    end

    // R6: HOST_IRQ = registered OR of start-of-cycle sources
    reg irq_src;
    always @* begin
        irq_src = |(irq_flags & irq_mask);
        for (k = 0; k < N; k = k + 1)
            irq_src = irq_src | (rxie[k] && !rx_empty[k]) | (txie[k] && !tx_full[k]);
    end

    // ------------------------------------------------------------ sequential
    always @(posedge clk) begin
        if (!rst_n) begin
            cycle <= 32'd0; cycle1 <= 32'd1;
            txovf <= 4'd0; rxunf <= 4'd0; rxovf_q <= 4'd0;
            irq_flags <= 8'd0; irq_mask <= 8'd0; rxie <= 4'd0; txie <= 4'd0;
            imem_map <= 8'hE4; chain <= 4'd0; loopback <= 1'b0; dmem_map <= 4'h4;
            sync1 <= 19'd0; sync2 <= 19'd0;
            gpio_out <= 19'd0; gpio_oe <= 19'd0; host_irq <= 1'b0;
            bank_busy <= 4'd0; dmem_busy <= 2'd0;
            for (ri = 0; ri < 19; ri = ri + 1) gpio_own[ri] <= 3'd0;
        end else begin
            cycle <= cycle1; cycle1 <= cycle1 + 32'd1;
            sync2 <= sync1;
            sync1 <= loopback ? loop_pad : pad_in;
            gpio_out <= out_n;
            gpio_oe  <= oe_n;
            host_irq <= irq_src;
            bank_busy <= (imem_we || imem_rd) ? (4'd1 << imem_addr[7:6]) : 4'd0;
            dmem_busy <= (dmem_hwe || dmem_rd) ? (2'd1 << dmem_haddr[9]) : 2'd0;

            // sticky FIFO flags (R4): host overflow/underflow; engine RXOVF set wins W1C
            if (reg_we && reg_addr == 8'h01) begin
                txovf <= txovf & ~reg_wdata[3:0];
                rxunf <= rxunf & ~reg_wdata[7:4];
                rxovf_q <= (rxovf_q & ~reg_wdata[11:8]) | rxovf_set;
            end else
                rxovf_q <= rxovf_q | rxovf_set;
            if (h_txpush && tx_full[h_txpush_e]) txovf[h_txpush_e] <= 1'b1;
            if ((h_rxpop && rx_empty[h_rxpop_e]) || h_rxunf) rxunf[h_rxpop_e] <= 1'b1;

            // IRQ flags: host W1C, then engine clear, then engine set (set wins, P8)
            if (reg_we && reg_addr == 8'h03) begin
                irq_flags <= ((irq_flags & ~reg_wdata[7:0]) & ~clr_all) | set_all;
                irq_mask <= reg_wdata[15:8]; rxie <= reg_wdata[19:16]; txie <= reg_wdata[23:20];
            end else
                irq_flags <= (irq_flags & ~clr_all) | set_all;

            if (reg_we) begin
                case (reg_addr)
                8'h06: for (ri = 0; ri < 10; ri = ri + 1) gpio_own[ri] <= reg_wdata[3*ri +: 3];
                8'h07: for (ri = 10; ri < 19; ri = ri + 1) gpio_own[ri] <= reg_wdata[3*(ri-10) +: 3];
                8'h08: imem_map <= reg_wdata[7:0];
                8'h09: chain <= reg_wdata[3:0];
                8'h0A: loopback <= reg_wdata[0];
                8'h0B: dmem_map <= reg_wdata[3:0];
                default: ;
                endcase
            end
        end
    end

    // bank of a host read, to select its word in the next cycle
    always @(posedge clk) begin
        ih_bank <= imem_addr[7:6];
        dh_bank <= dmem_haddr[9];
    end

    // ------------------------------------------------------------ register read mux
    wire [1:0] r_e  = reg_addr[5:4] - 2'd1;
    wire [3:0] d_t  = reg_addr[6:3] - 4'd10;             // (addr - 0x50) >> 3
    wire [1:0] d_e  = d_t[1:0];
    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_ok = &{1'b0, d_t[3:2]};
    /* verilator lint_on UNUSEDSIGNAL */
    reg  [31:0] own_lo, own_hi, lvls;
    always @* begin
        own_lo = 32'd0; own_hi = 32'd0; lvls = 32'd0;
        for (i = 0; i < 10; i = i + 1) own_lo[3*i +: 3] = gpio_own[i];
        for (i = 10; i < 19; i = i + 1) own_hi[3*(i-10) +: 3] = gpio_own[i];
        for (k = 0; k < N; k = k + 1) lvls[8*k +: 8] = {rx_level[k], tx_level[k]};
        reg_rdata = 32'd0;
        if (reg_addr == 8'h00)      reg_rdata = {28'd0, en_q[3], en_q[2], en_q[1], en_q[0]};
        else if (reg_addr == 8'h01) reg_rdata = {20'd0, rxovf_q, rxunf, txovf};
        else if (reg_addr == 8'h02) reg_rdata = lvls;
        else if (reg_addr == 8'h03) reg_rdata = {8'd0, txie, rxie, irq_mask, irq_flags};
        else if (reg_addr == 8'h04) reg_rdata = cycle;
        else if (reg_addr == 8'h05) reg_rdata = {13'd0, sync2};
        else if (reg_addr == 8'h06) reg_rdata = own_lo;
        else if (reg_addr == 8'h07) reg_rdata = own_hi;
        else if (reg_addr == 8'h08) reg_rdata = {24'd0, imem_map};
        else if (reg_addr == 8'h09) reg_rdata = {28'd0, chain};
        else if (reg_addr == 8'h0A) reg_rdata = {30'd0, slot2_req, loopback};
        else if (reg_addr == 8'h0B) reg_rdata = {28'd0, dmem_map};
        else if (reg_addr >= 8'h10 && reg_addr < 8'h50) reg_rdata = erd[r_e] | est[places[2*r_e +: 2]];
        else if (reg_addr >= 8'h50 && reg_addr < 8'h70) reg_rdata = edb[places[2*d_e +: 2]];
    end
endmodule

// 4:1 word select with its own registered one-hot select: q = d[nxt of the clk
// before]. keep_hierarchy stops synthesis from merging the select flops of the
// instances into one set (keep on the reg does not).
/* verilator lint_off DECLFILENAME */
(* keep_hierarchy *)
module sel4 #(parameter W = 32) (
    input  wire clk, input wire rst_n, input wire [1:0] nxt, input wire [4*W-1:0] d, output wire [W-1:0] q
);
    reg [3:0] s;
    always @(posedge clk) s <= !rst_n ? 4'd1 : 4'd1 << nxt;
    assign q = ({W{s[0]}} & d[0 +: W]) | ({W{s[1]}} & d[W +: W]) | ({W{s[2]}} & d[2*W +: W]) | ({W{s[3]}} & d[3*W +: W]);
endmodule
`default_nettype wire
