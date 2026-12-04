// core.v: everything inside the chip except the SPI host link and the pads
// (docs/microarch.md §1): 4 engines, instruction and data memory, per-engine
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
    parameter FLOP_MEM = 0               // 1: flip-flop IMEM/DMEM instead of SRAM macros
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
    reg  [31:0] c_clkdiv   [0:N-1];
    reg  [31:0] c_execctrl [0:N-1];
    reg  [31:0] c_shiftctl [0:N-1];
    reg  [31:0] c_pinctrl  [0:N-1];
    reg  [7:0]  c_crccfg   [0:N-1];
    reg  [31:0] c_crcpoly  [0:N-1];
    reg  [4:0]  c_stuffctl [0:N-1];
    reg  [18:0] c_patmask  [0:N-1];                    // one bit per GPIO (regmap)
    reg  [18:0] c_patval   [0:N-1];
    reg  [23:0] c_period   [0:N-1];                    // R12: 16.8 fixed point

    // ------------------------------------------------------------ memories
    wire [127:0] ib_dout;                // IMEM bank b read data
    wire [63:0]  db_dout;                // DMEM bank b read data
    reg  [1:0]   ih_bank;                // bank of last cycle's host IMEM read
    reg          dh_bank;                // bank of last cycle's host DMEM read

    // ------------------------------------------------------------ host write decode
    wire        w_ctrl   = reg_we && reg_addr == 8'h00;
    wire        w_eng    = reg_we && reg_addr >= 8'h10 && reg_addr < 8'h50;
    wire [1:0]  w_e      = reg_addr[5:4] - 2'd1;          // (addr - 0x10) >> 4
    wire [3:0]  w_k      = reg_addr[3:0];

    // ------------------------------------------------------------ engines
    wire [7:0]  pc       [0:N-1];
    wire [7:0]  faddr    [0:N-1];
    wire        tx_pop   [0:N-1];
    wire        epush    [0:N-1];
    wire [31:0] epush_d  [0:N-1];
    wire        erxovf   [0:N-1];
    wire [7:0]  eirq_set [0:N-1];
    wire [7:0]  eirq_clr [0:N-1];
    wire        edm_we   [0:N-1];
    wire [9:0]  edm_addr [0:N-1];
    wire [9:0]  edm_next [0:N-1];
    wire [31:0] edm_wd   [0:N-1];
    wire [18:0] pin_next [0:N-1];
    wire [18:0] oe_next  [0:N-1];
    wire [18:0] pin_q    [0:N-1];
    wire [18:0] oe_q     [0:N-1];
    wire        en_q     [0:N-1];
    wire [31:0] dx [0:N-1], dy [0:N-1], disr [0:N-1], dosr [0:N-1], ddl [0:N-1];
    wire [31:0] dstamp [0:N-1], dcrc [0:N-1], dmst [0:N-1], dstat [0:N-1];
    wire [18:0] dsnap [0:N-1];
    wire [9:0]  ddptr [0:N-1];

    // FIFOs
    wire        tx_full  [0:N-1];
    wire        tx_empty [0:N-1];
    wire        rx_full  [0:N-1];
    wire        rx_empty [0:N-1];
    wire [3:0]  tx_level [0:N-1];
    wire [3:0]  rx_level [0:N-1];
    wire [31:0] tx_head  [0:N-1];
    wire [31:0] rx_head  [0:N-1];

    genvar e;
    generate for (e = 0; e < N; e = e + 1) begin : g_eng
        wire [1:0] bank   = pc[e][7:6];
        wire       fok    = (imem_map[2*bank +: 2] == e) && !bank_busy[bank];
        wire [1:0] downs  = {dmem_map[3:2] == e, dmem_map[1:0] == e};
        wire [1:0] nxt    = e + 1;
        // push target: own RX FIFO, or engine e+1's TX FIFO when chained (R25)
        wire       pfull  = chain[e] ? tx_full[nxt] : rx_full[e];
        wire       we_e   = w_eng && w_e == e;

        if (e < 2) begin : g_on                       // DIAGNOSTIC: engines 2, 3 tied off
            engine #(.ID(e)) u_eng (
                .clk(clk), .rst_n(rst_n),
                .cfg_clkdiv(c_clkdiv[e]), .cfg_execctrl(c_execctrl[e]),
                .cfg_shiftctrl(c_shiftctl[e]), .cfg_pinctrl(c_pinctrl[e]),
                .cfg_crccfg(c_crccfg[e]), .cfg_crcpoly(c_crcpoly[e]),
                .cfg_stuffctrl(c_stuffctl[e]), .cfg_patmask(c_patmask[e]),
                .cfg_patval(c_patval[e]), .cfg_period(c_period[e]),
                .dmem_own(downs),
                .h_ctrl_we(w_ctrl), .h_en(reg_wdata[e]), .h_restart(reg_wdata[4+e]),
                .h_divsync(reg_wdata[8+e]), .h_step(reg_wdata[12+e]),
                .h_pc_we(we_e && w_k == 4'd4), .h_pc(reg_wdata[7:0]),
                .h_instr_we(we_e && w_k == 4'd5), .h_instr(reg_wdata),
                .h_crc_we(we_e && w_k == 4'd8), .h_crc(reg_wdata),
                .h_dptr_we(we_e && w_k == 4'd13), .h_dptr(reg_wdata[9:0]),
                .cycle(cycle), .gpio(sync2), .irq_flags(irq_flags),
                .pc_o(pc[e]), .fetch_addr(faddr[e]), .instr(ib_dout[32*bank +: 32]), .fetch_ok(fok),
                .tx_empty(tx_empty[e]), .tx_head(tx_head[e]),
                .tx_level(tx_level[e]), .rx_level(rx_level[e]), .tx_pop(tx_pop[e]),
                .push_full(pfull), .push(epush[e]), .push_data(epush_d[e]), .rxovf(erxovf[e]),
                .irq_set(eirq_set[e]), .irq_clr(eirq_clr[e]),
                .dmem_busy(dmem_busy), .dmem_rdata(db_dout[32*edm_addr[e][9] +: 32]),
                .dmem_we(edm_we[e]), .dmem_addr(edm_addr[e]), .dmem_next(edm_next[e]), .dmem_wdata(edm_wd[e]),
                .pin_next(pin_next[e]), .oe_next(oe_next[e]), .pin_q(pin_q[e]), .oe_q(oe_q[e]),
                .enabled_o(en_q[e]),
                .x_o(dx[e]), .y_o(dy[e]), .isr_o(disr[e]), .osr_o(dosr[e]), .dl_o(ddl[e]),
                .stamp_o(dstamp[e]), .crc_o(dcrc[e]), .mstamp_o(dmst[e]),
                .snap_o(dsnap[e]), .dptr_o(ddptr[e]), .dbgstat_o(dstat[e])
            );
        end else begin : g_off
            engine_off #(.ID(e)) u_eng (
                .clk(clk), .rst_n(rst_n),
                .cfg_clkdiv(c_clkdiv[e]), .cfg_execctrl(c_execctrl[e]),
                .cfg_shiftctrl(c_shiftctl[e]), .cfg_pinctrl(c_pinctrl[e]),
                .cfg_crccfg(c_crccfg[e]), .cfg_crcpoly(c_crcpoly[e]),
                .cfg_stuffctrl(c_stuffctl[e]), .cfg_patmask(c_patmask[e]),
                .cfg_patval(c_patval[e]), .cfg_period(c_period[e]),
                .dmem_own(downs),
                .h_ctrl_we(w_ctrl), .h_en(reg_wdata[e]), .h_restart(reg_wdata[4+e]),
                .h_divsync(reg_wdata[8+e]), .h_step(reg_wdata[12+e]),
                .h_pc_we(we_e && w_k == 4'd4), .h_pc(reg_wdata[7:0]),
                .h_instr_we(we_e && w_k == 4'd5), .h_instr(reg_wdata),
                .h_crc_we(we_e && w_k == 4'd8), .h_crc(reg_wdata),
                .h_dptr_we(we_e && w_k == 4'd13), .h_dptr(reg_wdata[9:0]),
                .cycle(cycle), .gpio(sync2), .irq_flags(irq_flags),
                .pc_o(pc[e]), .fetch_addr(faddr[e]), .instr(ib_dout[32*bank +: 32]), .fetch_ok(fok),
                .tx_empty(tx_empty[e]), .tx_head(tx_head[e]),
                .tx_level(tx_level[e]), .rx_level(rx_level[e]), .tx_pop(tx_pop[e]),
                .push_full(pfull), .push(epush[e]), .push_data(epush_d[e]), .rxovf(erxovf[e]),
                .irq_set(eirq_set[e]), .irq_clr(eirq_clr[e]),
                .dmem_busy(dmem_busy), .dmem_rdata(db_dout[32*edm_addr[e][9] +: 32]),
                .dmem_we(edm_we[e]), .dmem_addr(edm_addr[e]), .dmem_next(edm_next[e]), .dmem_wdata(edm_wd[e]),
                .pin_next(pin_next[e]), .oe_next(oe_next[e]), .pin_q(pin_q[e]), .oe_q(oe_q[e]),
                .enabled_o(en_q[e]),
                .x_o(dx[e]), .y_o(dy[e]), .isr_o(disr[e]), .osr_o(dosr[e]), .dl_o(ddl[e]),
                .stamp_o(dstamp[e]), .crc_o(dcrc[e]), .mstamp_o(dmst[e]),
                .snap_o(dsnap[e]), .dptr_o(ddptr[e]), .dbgstat_o(dstat[e])
            );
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
    integer ri, rk;               // loop indices of the clocked block (its own, so
                                  // synthesis never infers them as registers)
    always @* begin
        set_all = 8'd0; clr_all = 8'd0; rxovf_set = 4'd0;
        for (k = 0; k < N; k = k + 1) begin
            set_all = set_all | eirq_set[k];
            clr_all = clr_all | eirq_clr[k];
            rxovf_set[k] = erxovf[k];
        end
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
            cycle <= 32'd0;
            txovf <= 4'd0; rxunf <= 4'd0; rxovf_q <= 4'd0;
            irq_flags <= 8'd0; irq_mask <= 8'd0; rxie <= 4'd0; txie <= 4'd0;
            imem_map <= 8'hE4; chain <= 4'd0; loopback <= 1'b0; dmem_map <= 4'h4;
            sync1 <= 19'd0; sync2 <= 19'd0;
            gpio_out <= 19'd0; gpio_oe <= 19'd0; host_irq <= 1'b0;
            bank_busy <= 4'd0; dmem_busy <= 2'd0;
            for (ri = 0; ri < 19; ri = ri + 1) gpio_own[ri] <= 3'd0;
            for (rk = 0; rk < N; rk = rk + 1) begin
                c_clkdiv[rk] <= 32'h0001_0000; c_execctrl[rk] <= 32'h0000_FF00;
                c_shiftctl[rk] <= 32'h0000_000C; c_pinctrl[rk] <= 32'd0;
                c_crccfg[rk] <= 8'd0; c_crcpoly[rk] <= 32'd0; c_stuffctl[rk] <= 5'd5;
                c_patmask[rk] <= 19'd0; c_patval[rk] <= 19'd0; c_period[rk] <= 24'd0;
            end
        end else begin
            cycle <= cycle + 32'd1;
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
            if (w_eng) begin
                case (w_k)
                4'd0:  c_clkdiv[w_e]   <= reg_wdata & 32'hFFFF_FF00;
                4'd1:  c_execctrl[w_e] <= reg_wdata & 32'h7FFF_FFFF;
                4'd2:  c_shiftctl[w_e] <= reg_wdata & 32'h000F_FFFF;
                4'd3:  c_pinctrl[w_e]  <= reg_wdata & 32'h3FFF_FFFF;
                4'd6:  c_crccfg[w_e]   <= reg_wdata[7:0];
                4'd7:  c_crcpoly[w_e]  <= reg_wdata;
                4'd9:  c_stuffctl[w_e] <= reg_wdata[4:0];
                4'd10: c_patmask[w_e]  <= reg_wdata[18:0];
                4'd11: c_patval[w_e]   <= reg_wdata[18:0];
                4'd12: c_period[w_e]   <= reg_wdata[23:0];
                default: ;                                   // PC, INSTR, CRCVAL, DPTR: engine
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
        else if (reg_addr == 8'h0A) reg_rdata = {31'd0, loopback};
        else if (reg_addr == 8'h0B) reg_rdata = {28'd0, dmem_map};
        else if (reg_addr >= 8'h10 && reg_addr < 8'h50) begin
            case (reg_addr[3:0])
            4'd0:  reg_rdata = c_clkdiv[r_e];
            4'd1:  reg_rdata = c_execctrl[r_e];
            4'd2:  reg_rdata = c_shiftctl[r_e];
            4'd3:  reg_rdata = c_pinctrl[r_e];
            4'd4:  reg_rdata = {24'd0, pc[r_e]};
            4'd6:  reg_rdata = {24'd0, c_crccfg[r_e]};
            4'd7:  reg_rdata = c_crcpoly[r_e];
            4'd8:  reg_rdata = dcrc[r_e];
            4'd9:  reg_rdata = {27'd0, c_stuffctl[r_e]};
            4'd10: reg_rdata = {13'd0, c_patmask[r_e]};
            4'd11: reg_rdata = {13'd0, c_patval[r_e]};
            4'd12: reg_rdata = {8'd0, c_period[r_e]};
            4'd13: reg_rdata = {22'd0, ddptr[r_e]};
            4'd14: reg_rdata = dmst[r_e];
            default: reg_rdata = 32'd0;
            endcase
        end else if (reg_addr >= 8'h50 && reg_addr < 8'h70) begin
            case (reg_addr[2:0])
            3'd0: reg_rdata = dx[d_e];
            3'd1: reg_rdata = dy[d_e];
            3'd2: reg_rdata = disr[d_e];
            3'd3: reg_rdata = dosr[d_e];
            3'd4: reg_rdata = ddl[d_e];
            3'd5: reg_rdata = dstat[d_e];
            3'd6: reg_rdata = dstamp[d_e];
            default: reg_rdata = {13'd0, dsnap[d_e]};
            endcase
        end
    end
endmodule

`default_nettype wire
