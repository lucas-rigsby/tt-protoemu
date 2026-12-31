// engine.v: one datapath shared by all four protocol engines (R9).
//
// Each engine owns every 4th clk (engine e commits when CYCLE[1:0] = e). Its
// instruction takes two clks, as in experiments/interleave:
//   stage 1 (state in a_*): IMEM word, FIFO and DMEM words, operand select,
//           static jump conditions and the deadline compare go to q_* flops;
//   stage 2 (state in r_*): shift, ALU, pins, next PC and every state update.
// The other two engines wait in b_* and c_*: r -> b -> c -> a -> r.
// Fast mode (slot2): engines 0 and 1 swap between a_* and r_* and commit every
// 2nd clk; engines 2 and 3 are parked in c_* and b_*. core.v changes the mode
// only when CYCLE[1:0] goes to 0, where both orders agree.
// The rules follow sw/iss/iss.py here; lockstep compares every clk.
//
// cfg1_* belongs to the engine in stage 1, cfg_* to the one in stage 2. Host
// strobes apply in stage 2 (core.v holds a write one clk when needed). The R35
// match stamp runs every clk for every engine, so it lives in core.v.
`default_nettype none

module engine #(
    parameter SLOT2_RV = 0
) (
    input  wire        slot2,          // fast mode: two engines, each every 2nd clk
    input  wire        clk,
    input  wire        rst_n,
    // ---- stage 1 inputs
    input  wire [31:0] cfg1_execctrl,
    input  wire [31:0] cfg1_shiftctrl,
    input  wire [31:0] cycle1,         // CYCLE of the stage 2 clk (CYCLE + 1)
    input  wire [31:0] mstamp1,
    input  wire        dmem_busy1,     // host used the DPTR bank last clk
    output wire [7:0]  a_pc_o,
    output wire [9:0]  a_dptr_o,
    output wire [18:0] a_pin_o, a_oe_o,
    output wire        a_en_o,
    output wire [31:0] a_x_o, a_y_o, a_isr_o, a_osr_o, a_dl_o, a_stamp_o, a_crc_o, a_dbg_o,
    output wire [18:0] a_snap_o,
    output wire [7:0]  b_pc_o,
    output wire [9:0]  b_dptr_o,
    output wire [18:0] b_pin_o, b_oe_o,
    output wire        b_en_o,
    output wire [31:0] b_x_o, b_y_o, b_isr_o, b_osr_o, b_dl_o, b_stamp_o, b_crc_o, b_dbg_o,
    output wire [18:0] b_snap_o,
    output wire [7:0]  c_pc_o,
    output wire [9:0]  c_dptr_o,
    output wire [18:0] c_pin_o, c_oe_o,
    output wire        c_en_o,
    output wire [31:0] c_x_o, c_y_o, c_isr_o, c_osr_o, c_dl_o, c_stamp_o, c_crc_o, c_dbg_o,
    output wire [18:0] c_snap_o,
    input  wire        pattern_ok,     // stage 2 engine's R24 match
    // ---- stage 2 configuration (docs/regmap.md, engine block k = 0..12)
    input  wire [31:0] cfg_clkdiv,
    input  wire [31:0] cfg_execctrl,
    input  wire [31:0] cfg_shiftctrl,
    input  wire [31:0] cfg_pinctrl,
    input  wire [7:0]  cfg_crccfg,
    input  wire [31:0] cfg_crcpoly,
    input  wire [4:0]  cfg_stuffctrl,
    input  wire [18:0] cfg_patmask,
    input  wire [23:0] cfg_period,         // R12: 16.8
    input  wire [1:0]  dmem_own,       // DMEM banks this engine owns (DMEM_MAP)
    // ---- host strobes (applied after the engine update: host wins)
    input  wire        h_ctrl_we,      // CTRL write: enable := h_en
    input  wire        h_en,
    input  wire        h_restart,
    input  wire        h_divsync,
    input  wire        h_step,
    input  wire        h_pc_we,
    input  wire [7:0]  h_pc,
    input  wire        h_instr_we,
    input  wire [31:0] h_instr,
    input  wire        h_crc_we,
    input  wire [31:0] h_crc,
    input  wire        h_dptr_we,
    input  wire [9:0]  h_dptr,
    // ---- shared inputs
    input  wire [31:0] cycle,          // CYCLE, registered
    input  wire [18:0] gpio,           // synchronized GPIO (or loopback), R10/R27
    input  wire [7:0]  irq_flags,
    // ---- instruction memory
    output wire [7:0]  pc_o,           // current pc (flop IMEM reads IMEM[pc])
    output wire [7:0]  fetch_addr,     // next pc (SRAM samples it at the edge)
    input  wire [31:0] instr,
    input  wire        fetch_ok,
    // ---- FIFOs
    input  wire        tx_empty,
    input  wire [31:0] tx_head,
    input  wire [3:0]  tx_level,
    input  wire [3:0]  rx_level,
    output reg         tx_pop,
    input  wire        push_full,      // RX FIFO, or engine e+1's TX FIFO when chained
    output reg         push,
    output reg  [31:0] push_data,
    output reg         rxovf,
    // ---- IRQ flags
    output reg  [7:0]  irq_set,
    output reg  [7:0]  irq_clr,
    // ---- data memory (R36)
    //      // host accessed bank b in the previous cycle
    input  wire [31:0] dmem_rdata,     // DMEM[DPTR]
    output reg         dmem_we,
    output wire [9:0]  dmem_addr,      // DPTR (push writes here)
    output wire [9:0]  dmem_next,      // DPTR in the next cycle (the SRAM reads it at the edge)
    output reg  [31:0] dmem_wdata,
    // ---- pins
    output reg  [18:0] pin_next,       // the output flops capture the owner-muxed next value
    output reg  [18:0] oe_next,
    output wire [18:0] pin_q,
    output wire [18:0] oe_q,
    // ---- state for the register read mux and debug (regmap)
    output wire        enabled_o,
    output wire [31:0] x_o, y_o, isr_o, osr_o, dl_o, stamp_o, crc_o,
    output wire [18:0] snap_o,
    output wire [31:0] dbgstat_o
);

    // ------------------------------------------------------------ state
    reg        r_en;
    reg [7:0]  r_pc;
    reg [31:0] r_x, r_y, r_isr, r_osr;
    reg [5:0]  r_isr_cnt, r_osr_cnt;
    reg [31:0] r_dl;
    reg [7:0]  r_pacc;
    reg [31:0] r_stamp;
    reg [18:0] r_snap;
    reg [9:0]  r_dptr;
    reg        r_dend, r_dfresh;
    reg [31:0] r_crc;
    reg [4:0]  r_delay;
    reg        r_stalled, r_irqarm;
    reg [31:0] r_xword;
    reg        r_xpend, r_xhost, r_steppend;
    reg        r_timeout, r_stufferr, r_stuffed;
    reg [1:0]  r_stuffen;
    reg [3:0]  r_txrun, r_rxrun;
    reg        r_txlast, r_rxlast;
    reg [18:0] r_pin, r_oe;
    reg [16:0] r_divcnt;
    reg [7:0]  r_divacc;

    // the other engine's state (stage 1)
    reg        a_en;
    reg [7:0]  a_pc;
    reg [31:0] a_x, a_y, a_isr, a_osr;
    reg [5:0]  a_isr_cnt, a_osr_cnt;
    reg [31:0] a_dl;
    reg [7:0]  a_pacc;
    reg [31:0] a_stamp;
    reg [18:0] a_snap;
    reg [9:0]  a_dptr;
    reg        a_dend, a_dfresh;
    reg [31:0] a_crc;
    reg [4:0]  a_delay;
    reg        a_stalled, a_irqarm;
    reg [31:0] a_xword;
    reg        a_xpend, a_xhost, a_steppend;
    reg        a_timeout, a_stufferr, a_stuffed;
    reg [1:0]  a_stuffen;
    reg [3:0]  a_txrun, a_rxrun;
    reg        a_txlast, a_rxlast;
    reg [18:0] a_pin, a_oe;
    reg [16:0] a_divcnt;
    reg [7:0]  a_divacc;
    // engines waiting for their turn: r -> b -> c -> a (parked in fast mode)
    reg        b_en;
    reg [7:0]  b_pc;
    reg [31:0] b_x, b_y, b_isr, b_osr;
    reg [5:0]  b_isr_cnt, b_osr_cnt;
    reg [31:0] b_dl;
    reg [7:0]  b_pacc;
    reg [31:0] b_stamp;
    reg [18:0] b_snap;
    reg [9:0]  b_dptr;
    reg        b_dend;
    reg [31:0] b_crc;
    reg [4:0]  b_delay;
    reg        b_stalled, b_irqarm;
    reg [31:0] b_xword;
    reg        b_xpend, b_xhost, b_steppend;
    reg        b_timeout, b_stufferr, b_stuffed;
    reg [1:0]  b_stuffen;
    reg [3:0]  b_txrun, b_rxrun;
    reg        b_txlast, b_rxlast;
    reg [18:0] b_pin, b_oe;
    reg [16:0] b_divcnt;
    reg [7:0]  b_divacc;
    reg        c_en;
    reg [7:0]  c_pc;
    reg [31:0] c_x, c_y, c_isr, c_osr;
    reg [5:0]  c_isr_cnt, c_osr_cnt;
    reg [31:0] c_dl;
    reg [7:0]  c_pacc;
    reg [31:0] c_stamp;
    reg [18:0] c_snap;
    reg [9:0]  c_dptr;
    reg        c_dend;
    reg [31:0] c_crc;
    reg [4:0]  c_delay;
    reg        c_stalled, c_irqarm;
    reg [31:0] c_xword;
    reg        c_xpend, c_xhost, c_steppend;
    reg        c_timeout, c_stufferr, c_stuffed;
    reg [1:0]  c_stuffen;
    reg [3:0]  c_txrun, c_rxrun;
    reg        c_txlast, c_rxlast;
    reg [18:0] c_pin, c_oe;
    reg [16:0] c_divcnt;
    reg [7:0]  c_divacc;

    // stage 1 results
    reg [31:0] q_w;               // instruction
    reg        q_issue;           // a slot with a fetched word (or a host issue)
    reg        q_host;            // ... of a disabled engine (STEP / INSTR)
    reg        q_exec;            // q_issue and no delay left: execute
    reg [31:0] q_srcv;            // IN / MOV source, except pins
    reg        q_srcpins;
    reg [31:0] q_osrw;            // OUT / PULL source word
    reg        q_ap;              // this OUT autopulls
    reg        q_pullok;          // the pull source is ready
    reg        q_take;            // JMP condition, except pin and pattern
    reg        q_reached;         // R12: D is reached in the stage 2 clk

    // ------------------------------------------------------------ next state
    reg        n_en;
    reg [7:0]  n_pc;
    reg [31:0] n_x, n_y, n_isr, n_osr;
    reg [5:0]  n_isr_cnt, n_osr_cnt;
    reg [31:0] n_dl;
    reg [7:0]  n_pacc;
    reg [31:0] n_stamp;
    reg [18:0] n_snap;
    reg [9:0]  n_dptr;
    reg        n_dend, n_dfresh;
    reg [31:0] n_crc;
    reg [4:0]  n_delay;
    reg        n_stalled, n_irqarm;
    reg [31:0] n_xword;
    reg        n_xpend, n_xhost, n_steppend;
    reg        n_timeout, n_stufferr, n_stuffed;
    reg [1:0]  n_stuffen;
    reg [3:0]  n_txrun, n_rxrun;
    reg        n_txlast, n_rxlast;
    reg [18:0] n_pin, n_oe;
    reg [16:0] n_divcnt;
    reg [7:0]  n_divacc;

    // ------------------------------------------------------------ config fields
    wire [7:0]  wrap_bot   = cfg_execctrl[7:0];
    wire [7:0]  wrap_top   = cfg_execctrl[15:8];
    wire [4:0]  jmp_pin    = cfg_execctrl[20:16];
    wire [2:0]  side_n     = cfg_execctrl[23:21];
    wire        side_opt   = cfg_execctrl[24];
    wire        side_dir   = cfg_execctrl[25];
    wire        autopush   = cfg_shiftctrl[0];
    wire        in_right   = cfg_shiftctrl[2];
    wire        out_right  = cfg_shiftctrl[3];
    wire [5:0]  push_th    = (cfg_shiftctrl[9:4] == 6'd0 || cfg_shiftctrl[9:4] >= 6'd32)
                             ? 6'd32 : cfg_shiftctrl[9:4];
    wire [5:0]  pull_th    = thresh(cfg_shiftctrl[15:10]);
    wire        dmem_push  = cfg_shiftctrl[18];
    wire        dmem_pull  = cfg_shiftctrl[19];
    wire [4:0]  out_base   = cfg_pinctrl[4:0];
    wire [5:0]  out_cnt    = cfg_pinctrl[10:5];
    wire [4:0]  set_base   = cfg_pinctrl[15:11];
    wire [5:0]  set_cnt    = {2'b00, cfg_pinctrl[19:16]};
    wire [4:0]  in_base    = cfg_pinctrl[24:20];
    wire [4:0]  side_base  = cfg_pinctrl[29:25];
    wire [1:0]  crc_src    = cfg_crccfg[7:6];
    wire        crc_msb    = cfg_crccfg[5];
    wire [4:0]  crc_wm1    = cfg_crccfg[4:0];
    wire [31:0] crc_mask   = 32'hFFFF_FFFF >> (5'd31 - crc_wm1);
    wire [3:0]  st_n       = cfg_stuffctrl[3:0];
    wire        st_ones    = cfg_stuffctrl[4];

    wire [31:0] gpio32     = {13'd0, gpio};
    wire [63:0] gpio2      = {gpio32, gpio32};
    wire [31:0] in_pins    = gpio2[{1'b0, in_base} +: 32];     // rotate: IN_BASE -> bit 0
    wire        pin_bit    = gpio32[jmp_pin];
    wire        reached    = q_reached;

    // ------------------------------------------------------------ helpers
    function [31:0] nmask(input [5:0] n);                        // n = 1..32
        nmask = 32'hFFFF_FFFF >> (6'd32 - n);
    endfunction

    // pins: write `cnt` pins from `base` (mod 32) with val[0..cnt-1]; GPIO 19..31 do not exist
    // (one 32-bit rotate of the value and of the count mask: pin p gets val[(p - base) mod 32])
    function [31:0] rotl(input [31:0] v, input [4:0] b);
        rotl = (v << b) | (v >> (6'd32 - {1'b0, b}));            // b = 0: v >> 32 is 0
    endfunction

    /* verilator lint_off UNUSEDSIGNAL */            // rotated bits 19..31: GPIO that does not exist
    function [18:0] win(input [18:0] reg_in, input [4:0] base, input [5:0] cnt, input [31:0] val);
        reg [31:0] m, mr, vr;
        begin
            m  = ~(32'hFFFF_FFFF << cnt);                 // cnt 0..32 (32 shifts to 0: all ones)
            mr = rotl(m, base);
            vr = rotl(val, base);
            win = (reg_in & ~mr[18:0]) | (vr[18:0] & mr[18:0]);
        end
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */


    // R23 run counter after a data bit b
    function [3:0] run_next(input [3:0] run, input last, input b, input ones);
        if (ones) run_next = b ? run + 4'd1 : 4'd0;
        else         run_next = (run != 4'd0 && b == last) ? run + 4'd1 : 4'd1;
    endfunction

    // R36: DPTR advance within the owned region; returns {wrapped, next}
    function [10:0] dptr_adv(input [9:0] d, input [1:0] own);
        begin
            if (own == 2'b11)      dptr_adv = (d == 10'd1023) ? {1'b1, 10'd0}   : {1'b0, d + 10'd1};
            else if (own == 2'b01) dptr_adv = (d == 10'd511)  ? {1'b1, 10'd0}   : {1'b0, d + 10'd1};
            else                        dptr_adv = (d == 10'd1023) ? {1'b1, 10'd512} : {1'b0, d + 10'd1};
        end
    endfunction

    // ------------------------------------------------------------ decode
    function [5:0] thresh(input [5:0] t);
        thresh = (t == 6'd0 || t >= 6'd32) ? 6'd32 : t;
    endfunction

    wire [31:0] w1   = a_xpend ? a_xword : instr;
    wire [2:0]  op1  = w1[31:29];
    wire        ap1  = cfg1_shiftctrl[1] && a_osr_cnt >= thresh(cfg1_shiftctrl[15:10]);
    wire        dp1  = cfg1_shiftctrl[19];
    wire [3:0]  lvl1 = cfg1_execctrl[26] ? rx_level : tx_level;
    wire [31:0] dl_d = cycle1 - a_dl;
    wire        host1 = !a_en && (a_steppend || (a_xpend && a_xhost));
    wire        iss1  = ((a_en && a_divcnt[16:2] == 15'd0 && !(slot2 && a_divcnt[1])) || host1) && fetch_ok;
    reg  [3:0]  src1;
    reg  [31:0] srcv1;
    reg         take1;
    // IN and MOV source: MOV's 4-bit encoding; IN's 3-bit field maps
    // pins x y null isr osr cycle delta -> 0 1 2 3 5 6 8 9
    always @* begin
        if (op1 == 3'd2)
            case (w1[18:16])
            3'd4: src1 = 4'd5;
            3'd5: src1 = 4'd6;
            3'd6: src1 = 4'd8;
            3'd7: src1 = 4'd9;
            default: src1 = {2'b00, w1[17:16]};
            endcase
        else
            src1 = w1[12:9];
        case (src1)
        4'd1:  srcv1 = a_x;
        4'd2:  srcv1 = a_y;
        4'd4:  srcv1 = (lvl1 < cfg1_execctrl[30:27]) ? 32'hFFFF_FFFF : 32'd0;
        4'd5:  srcv1 = a_isr;
        4'd6:  srcv1 = a_osr;
        4'd7:  srcv1 = a_crc;
        4'd8:  srcv1 = cycle1;
        4'd9, 4'd10: srcv1 = cycle1 - (src1[1] ? mstamp1 : a_stamp);    // since (R35), delta
        default: srcv1 = 32'd0;                                         // null; pins in stage 2
        endcase
        case (w1[18:15])
        4'd0:  take1 = 1'b1;
        4'd1:  take1 = (a_x == 32'd0);
        4'd2:  take1 = (a_x != 32'd0);
        4'd3:  take1 = (a_y == 32'd0);
        4'd4:  take1 = (a_y != 32'd0);
        4'd5:  take1 = (a_x != a_y);
        4'd7:  take1 = (a_osr_cnt < thresh(cfg1_shiftctrl[15:10]));
        4'd9:  take1 = a_timeout;
        4'd10: take1 = a_stufferr;
        4'd11: take1 = a_dend;
        4'd12: take1 = a_stuffed;                                       // v4
        default: take1 = 1'b0;                                          // pin, pattern: stage 2
        endcase
    end
    always @(posedge clk) begin
        q_w       <= w1;
        q_issue   <= iss1 && rst_n;
        q_host    <= iss1 && host1;
        q_exec    <= iss1 && rst_n && a_delay == 5'd0;
        q_srcv    <= srcv1;
        q_srcpins <= src1 == 4'd0;
        q_osrw    <= (op1 == 3'd4 || ap1) ? (dp1 ? dmem_rdata : tx_head) : a_osr;
        q_ap      <= ap1;
        q_pullok  <= dp1 ? (!a_dfresh && !dmem_busy1) : !tx_empty;
        q_take    <= take1;
        q_reached <= ~dl_d[31];
    end

    wire        from_exec = r_xpend;
    wire [31:0] w      = q_w;
    wire [2:0]  op     = w[31:29];
    wire [4:0]  idelay = w[28:24];
    wire [4:0]  iside  = w[23:19];
    wire [5:0]  n5     = (w[4:0] == 5'd0) ? 6'd32 : {1'b0, w[4:0]};
    wire [4:0]  wait_pin = in_base + w[4:0];                    // WAIT PIN source, modulo 32

    wire        host_issue = q_host;
    wire        issue      = q_issue;

    // The CRC unit and the DL adder take inputs that depend only on the instruction and
    // its operands, never on whether it stalls: a stall drops the results at the end
    // (crc_go, dl_we).
    wire [31:0] srcv    = q_srcpins ? in_pins : q_srcv;
    wire [31:0] out_l   = q_osrw >> (6'd32 - n5);               // OUT, left shift
    wire [31:0] crc_nxt;
    crc_unit u_crc (
        .crc(r_crc), .poly(cfg_crcpoly), .wm1(crc_wm1), .msb(crc_msb),
        .is_out(op[0]), .n(n5), .in_right(in_right), .out_right(out_right),
        .srcpins(q_srcpins), .gpio(gpio), .in_base(in_base), .src8(q_srcv[7:0]),
        .osrw(q_osrw), .nxt(crc_nxt)
    );

    // ------------------------------------------------------------ combinational step
    reg         stall;
    reg  [8:0]  acc9;
    reg  [8:0]  pacc9;
    reg  [7:0]  npc_exec;
    reg         npc_valid;
    reg  [31:0] data, v, isr_new, osr_w;
    reg  [5:0]  cnt;
    reg  [6:0]  sum7;
    reg         crc_go;
    reg         discard, ok, take, b;
    reg  [10:0] dadv;
    reg         pw, pw_oe;      // window write; target PINDIRS (else PINS)
    reg  [4:0]  pw_base;
    reg  [5:0]  pw_cnt;
    reg  [31:0] pw_data;
    reg  [18:0] pw_q, sw_q;     // the shared window writers' results
    reg         dl_we, dl_arm;  // DL update: (arm ? CYCLE + 1 : DL) + dl_op
    reg  [31:0] dl_op;
    reg  [4:0]  e_delay;
    reg  [2:0]  sdst;

    always @* begin
        // defaults: hold
        n_en = r_en;           n_pc = r_pc;
        n_x = r_x;             n_y = r_y;         n_isr = r_isr;   n_osr = r_osr;
        n_isr_cnt = r_isr_cnt; n_osr_cnt = r_osr_cnt;
        n_dl = r_dl;           n_pacc = r_pacc;   n_stamp = r_stamp; n_snap = r_snap;
        n_dptr = r_dptr;       n_dend = r_dend;   n_dfresh = 1'b0;   // R36: this cycle's events only
        n_crc = r_crc;         n_delay = r_delay;
        n_stalled = r_stalled; n_irqarm = r_irqarm;
        n_xword = r_xword;     n_xpend = r_xpend; n_xhost = r_xhost; n_steppend = r_steppend;
        n_timeout = r_timeout; n_stufferr = r_stufferr; n_stuffed = r_stuffed;
        n_stuffen = r_stuffen;
        n_txrun = r_txrun;     n_rxrun = r_rxrun; n_txlast = r_txlast; n_rxlast = r_rxlast;
        n_pin = r_pin;         n_oe = r_oe;
        n_divcnt = r_divcnt;   n_divacc = r_divacc;
        tx_pop = 1'b0; push = 1'b0; push_data = 32'd0; rxovf = 1'b0;
        irq_set = 8'd0; irq_clr = 8'd0;
        dmem_we = 1'b0; dmem_wdata = 32'd0;
        stall = 1'b0; npc_valid = 1'b0; npc_exec = 8'd0;
        pw = 1'b0; pw_oe = 1'b0; pw_base = 5'd0; pw_cnt = 6'd0; pw_data = 32'd0;
        pw_q = 19'd0; sw_q = 19'd0;
        dl_we = 1'b0; dl_arm = 1'b0; dl_op = 32'd0;
        data = 32'd0; v = 32'd0; isr_new = 32'd0; osr_w = 32'd0; cnt = 6'd0; sum7 = 7'd0;
        crc_go = 1'b0;
        discard = 1'b0; ok = 1'b0; take = 1'b0; b = 1'b0; dadv = 11'd0;
        acc9 = 9'd0; pacc9 = 9'd0; e_delay = idelay; sdst = 3'd0;

        // R9 clock divider (only while enabled). r_divcnt is the number of clks
        // until a slot is due, plus T - 1; this engine looks every T clks (4, or 2 in
        // fast mode) and takes the first look at or after the due clk. CLKDIV < T
        // means every look.
        if (r_en) begin
            if (r_divcnt[16:2] != 15'd0 || (slot2 && r_divcnt[1]))
                n_divcnt = r_divcnt - (slot2 ? 17'd2 : 17'd4);
            else if (cfg_clkdiv[31:18] == 14'd0 && (slot2 ? cfg_clkdiv[17:16] == 2'd1 : cfg_clkdiv[17:16] != 2'd0)) begin
                n_divcnt = slot2 ? 17'd1 : 17'd3; n_divacc = 8'd0;
            end else begin
                acc9     = {1'b0, r_divacc} + {1'b0, cfg_clkdiv[15:8]};
                n_divacc = acc9[7:0];
                n_divcnt = {cfg_clkdiv[31:16] == 16'd0, cfg_clkdiv[31:16]} - (slot2 ? 17'd2 : 17'd4)
                           + {16'd0, acc9[8]} + {15'd0, r_divcnt[1:0]};
            end
        end

        if (issue && host_issue)
            n_steppend = 1'b0;

        if (issue && r_delay != 5'd0) begin
            n_delay = r_delay - 5'd1;                                 // delay slot
        end else if (q_exec) begin
            // ======================================================== execute
            case (op)
            3'd0: begin                                                // JMP
                case (w[18:15])
                4'd6:  take = pin_bit;
                4'd8:  take = pattern_ok;
                4'd13: take = !pin_bit;                                // v4
                default: take = q_take;
                endcase
                if (w[18:15] == 4'd2) n_x = r_x - 32'd1;
                if (w[18:15] == 4'd4) n_y = r_y - 32'd1;
                if (take) begin npc_valid = 1'b1; npc_exec = w[7:0]; end
            end
            3'd1: begin                                                // WAIT
                case (w[17:15])
                3'd0: ok = (gpio32[w[4:0]] == w[18]);
                3'd1: ok = (gpio32[wait_pin] == w[18]);
                3'd2: begin
                    ok = (irq_flags[w[2:0]] == w[18]);
                    if (ok && w[18]) irq_clr[w[2:0]] = 1'b1;
                end
                3'd3, 3'd5: begin
                    ok = reached;
                    pacc9 = {1'b0, r_pacc} + {1'b0, cfg_period[7:0]};
                    dl_op = {16'd0, cfg_period[23:8]} + {31'd0, pacc9[8]};
                    if (ok && w[17:15] == 3'd5) begin                  // wait deadline+
                        n_pacc = pacc9[7:0];
                        dl_we  = 1'b1;
                    end
                end
                3'd4: ok = pattern_ok;
                default: begin                                         // change (R35)
                    ok = ((gpio & cfg_patmask) != r_snap);
                    if (ok) n_snap = gpio & cfg_patmask;
                end
                endcase
                if (ok)                    n_timeout = 1'b0;
                else if (w[14] && reached) n_timeout = 1'b1;
                else                       stall = 1'b1;
            end
            3'd2: begin                                                // IN
                data = srcv & nmask(n5);
                if (w[18:16] == 3'd7) n_stamp = cycle;
                if (w[18:16] == 3'd0 && n5 == 6'd1 && r_stuffen[1]) begin   // R23 RX destuff
                    b = data[0];
                    n_stuffed = (r_rxrun == st_n);
                    if (r_rxrun == st_n) begin
                        discard = 1'b1;
                        if (st_ones ? b : (b == r_rxlast)) n_stufferr = 1'b1;
                        n_rxlast = b;
                        n_rxrun  = st_ones ? {3'd0, b} : 4'd1;
                    end else begin
                        n_rxrun  = run_next(r_rxrun, r_rxlast, b, st_ones);
                        n_rxlast = b;
                    end
                end
                if (!discard) begin
                    if (in_right)
                        isr_new = (n5 == 6'd32) ? data : ((r_isr >> n5) | (data << (6'd32 - n5)));
                    else
                        isr_new = (r_isr << n5) | data;
                    sum7 = {1'b0, r_isr_cnt} + {1'b0, n5};
                    cnt = (sum7 > 7'd32) ? 6'd32 : sum7[5:0];
                    if (autopush && cnt >= push_th) begin
                        if (dmem_push) begin
                            dmem_we = 1'b1; dmem_wdata = isr_new;
                            dadv = dptr_adv(r_dptr, dmem_own);
                            n_dptr = dadv[9:0]; n_dend = r_dend | dadv[10]; n_dfresh = 1'b1;
                            isr_new = 32'd0; cnt = 6'd0;
                        end else if (push_full) begin
                            stall = 1'b1;
                        end else begin
                            push = 1'b1; push_data = isr_new;
                            isr_new = 32'd0; cnt = 6'd0;
                        end
                    end
                    if (!stall) begin
                        n_isr = isr_new; n_isr_cnt = cnt;
                        if (crc_src == 2'd1) crc_go = 1'b1;
                    end
                end
            end
            3'd3: begin                                                // OUT
                if (w[18:15] == 4'd0 && n5 == 6'd1 && r_stuffen[0] && r_txrun == st_n) begin
                    b = st_ones ? 1'b0 : !r_txlast;                    // R23 TX stuff bit
                    pw = 1'b1; pw_base = out_base; pw_cnt = out_cnt; pw_data = {31'd0, b};
                    n_txlast = b;
                    n_txrun  = st_ones ? 4'd0 : 4'd1;
                    n_stuffed = 1'b1;
                end else begin
                    cnt = r_osr_cnt;
                    if (q_ap) begin
                        cnt = 6'd0;
                        if (!q_pullok) stall = 1'b1;
                        else if (dmem_pull) begin
                            dadv = dptr_adv(r_dptr, dmem_own);
                            n_dptr = dadv[9:0]; n_dend = r_dend | dadv[10];
                        end else tx_pop = 1'b1;
                    end
                    data   = out_right ? q_osrw & nmask(n5) : out_l;
                    osr_w  = out_right ? q_osrw >> n5 : q_osrw << n5;
                    dl_op  = data;
                    dl_arm = !w[18];                                   // 7 arms, 8 does not
                    if (!stall) begin
                        n_osr = osr_w;
                        sum7 = {1'b0, cnt} + {1'b0, n5};
                        n_osr_cnt = (sum7 > 7'd32) ? 6'd32 : sum7[5:0];
                        if (crc_src == 2'd2) crc_go = 1'b1;
                        case (w[18:15])
                        4'd0: begin
                            pw = 1'b1; pw_base = out_base; pw_cnt = out_cnt; pw_data = data;
                            if (n5 == 6'd1 && r_stuffen[0]) begin
                                n_txrun = run_next(r_txrun, r_txlast, data[0], st_ones);
                                n_txlast = data[0];
                                n_stuffed = 1'b0;
                            end
                        end
                        4'd1: n_x = data;
                        4'd2: n_y = data;
                        4'd4: begin pw = 1'b1; pw_oe = 1'b1; pw_base = out_base; pw_cnt = out_cnt; pw_data = data; end
                        4'd5: begin npc_valid = 1'b1; npc_exec = data[7:0]; end
                        4'd6: begin n_isr = data; n_isr_cnt = n5; end
                        4'd7, 4'd8: dl_we = 1'b1;                           // v4 arm
                        4'd9: begin n_dptr = data[9:0]; n_dend = 1'b0; n_dfresh = 1'b1; end
                        default: ;                                          // null
                        endcase
                    end
                end
            end
            3'd4: begin                                                // PUSH / PULL
                if (!w[18]) begin
                    if (!(w[17] && r_isr_cnt < push_th) && !(w[15] && r_isr_cnt == 6'd0)) begin
                        if (dmem_push) begin
                            dmem_we = 1'b1; dmem_wdata = r_isr;
                            dadv = dptr_adv(r_dptr, dmem_own);
                            n_dptr = dadv[9:0]; n_dend = r_dend | dadv[10]; n_dfresh = 1'b1;
                            n_isr = 32'd0; n_isr_cnt = 6'd0;
                        end else if (push_full) begin
                            if (w[16]) stall = 1'b1;
                            else begin rxovf = 1'b1; n_isr = 32'd0; n_isr_cnt = 6'd0; end
                        end else begin
                            push = 1'b1; push_data = r_isr;
                            n_isr = 32'd0; n_isr_cnt = 6'd0;
                        end
                    end
                end else if (!(w[17] && r_osr_cnt < pull_th)) begin
                    if (q_pullok) begin
                        n_osr = q_osrw; n_osr_cnt = 6'd0;
                        if (dmem_pull) begin
                            dadv = dptr_adv(r_dptr, dmem_own);
                            n_dptr = dadv[9:0]; n_dend = r_dend | dadv[10];
                        end else tx_pop = 1'b1;
                    end else if (dmem_pull || w[16]) stall = 1'b1;
                    else begin n_osr = r_x; n_osr_cnt = 6'd0; end
                end
            end
            3'd5: begin                                                // MOV
                if (w[12:9] == 4'd9) n_stamp = cycle;
                v = srcv;
                if (w[14:13] == 2'd1) v = ~v;
                else if (w[14:13] == 2'd2) begin : brev
                    integer i;
                    reg [31:0] t;
                    for (i = 0; i < 32; i = i + 1) t[i] = v[31 - i];
                    v = t;
                end
                case (w[18:15])
                4'd0:  begin pw = 1'b1; pw_base = out_base; pw_cnt = out_cnt; pw_data = v; end
                4'd1:  n_x = v;
                4'd2:  n_y = v;
                4'd3:  begin pw = 1'b1; pw_oe = 1'b1; pw_base = out_base; pw_cnt = out_cnt; pw_data = v; end
                4'd4:  begin n_xword = v; n_xpend = 1'b1; n_xhost = 1'b0; e_delay = 5'd0; end
                4'd5:  begin npc_valid = 1'b1; npc_exec = v[7:0]; end
                4'd6:  begin n_isr = v; n_isr_cnt = 6'd0; end
                4'd7:  begin n_osr = v; n_osr_cnt = 6'd0; end
                4'd8:  n_crc = v & crc_mask;
                4'd9:  begin dl_we = 1'b1; dl_arm = 1'b1; dl_op = v; end   // v4 arm
                4'd10: begin dl_we = 1'b1; dl_op = v; end
                4'd11: begin n_dptr = v[9:0]; n_dend = 1'b0; n_dfresh = 1'b1; end
                default: ;
                endcase
            end
            3'd6: begin                                                // IRQ
                case (w[18:17])
                2'd0: irq_set[w[2:0]] = 1'b1;
                2'd1: irq_clr[w[2:0]] = 1'b1;
                default: begin
                    if (!r_irqarm) begin
                        irq_set[w[2:0]] = 1'b1; n_irqarm = 1'b1; stall = 1'b1;
                    end else if (irq_flags[w[2:0]]) begin
                        stall = 1'b1;
                    end else begin
                        n_irqarm = 1'b0;
                    end
                end
                endcase
            end
            default: begin                                             // SET
                sdst = w[18:16];
                case (sdst)
                3'd0: begin pw = 1'b1; pw_base = set_base; pw_cnt = set_cnt; pw_data = {16'd0, w[15:0]}; end
                3'd1: n_x = {16'd0, w[15:0]};
                3'd2: n_y = {16'd0, w[15:0]};
                3'd3: begin pw = 1'b1; pw_oe = 1'b1; pw_base = set_base; pw_cnt = set_cnt; pw_data = {16'd0, w[15:0]}; end
                default: begin
                    n_stuffen = w[1:0];
                    if (w[2]) begin
                        n_txrun = 4'd0; n_rxrun = 4'd0;
                        n_stufferr = 1'b0; n_stuffed = 1'b0;
                    end
                end
                endcase
            end
            endcase

            if (crc_go) n_crc = crc_nxt;                                   // one shared CRC unit
            if (dl_we)  n_dl  = (dl_arm ? cycle1 : r_dl) + dl_op;   // one DL adder

            // ======================================================== commit or stall
            if (stall) begin
                // only divider, step, irq-wait arming, the match stamp and side-set survive
                n_pc = r_pc;
                n_x = r_x; n_y = r_y; n_isr = r_isr; n_osr = r_osr;
                n_isr_cnt = r_isr_cnt; n_osr_cnt = r_osr_cnt;
                n_dl = r_dl; n_pacc = r_pacc; n_stamp = r_stamp; n_snap = r_snap;
                n_dptr = r_dptr; n_dend = r_dend; n_dfresh = 1'b0;
                n_crc = r_crc; n_delay = r_delay;
                n_xword = r_xword; n_xpend = r_xpend;
                n_xhost = (host_issue && from_exec) ? 1'b0 : r_xhost;  // disabled: one attempt
                n_timeout = r_timeout; n_stufferr = r_stufferr; n_stuffed = r_stuffed;
                n_stuffen = r_stuffen;
                n_txrun = r_txrun; n_rxrun = r_rxrun; n_txlast = r_txlast; n_rxlast = r_rxlast;
                n_stalled = 1'b1;
                tx_pop = 1'b0; push = 1'b0; rxovf = 1'b0; irq_clr = 8'd0; dmem_we = 1'b0;
            end else begin
                if (pw) begin
                    pw_q = win(pw_oe ? r_oe : r_pin, pw_base, pw_cnt, pw_data);
                    if (pw_oe) n_oe = pw_q; else n_pin = pw_q;
                end
                n_stalled = 1'b0;
                n_delay   = e_delay;
                if (from_exec && !(op == 3'd5 && w[18:15] == 4'd4)) begin
                    n_xpend = 1'b0; n_xhost = 1'b0;
                end
                if (npc_valid)              n_pc = npc_exec;
                else if (from_exec)         n_pc = r_pc;              // isa §6: no advance
                else if (r_pc == wrap_top)  n_pc = wrap_bot;
                else                        n_pc = r_pc + 8'd1;
            end

            // side-set (§4): applied at issue, even when the instruction stalls
            if (side_n != 3'd0 && (!side_opt || iside[4])) begin
                sw_q = win(side_dir ? n_oe : n_pin, side_base, {3'd0, side_n}, {27'd0, iside});
                if (side_dir) n_oe = sw_q; else n_pin = sw_q;
            end
        end

        // ======================================================== host writes win (isa §3.8)
        if (h_ctrl_we) begin
            n_en = h_en;
            if (h_restart) begin
                n_pc = wrap_bot;
                n_isr = 32'd0; n_osr = 32'd0; n_isr_cnt = 6'd0; n_delay = 5'd0;
                n_osr_cnt = 6'd32;
                n_stalled = 1'b0; n_irqarm = 1'b0;
                n_xpend = 1'b0; n_xhost = 1'b0;
                n_txrun = 4'd0; n_rxrun = 4'd0;
            end
            if (h_divsync) begin n_divcnt = slot2 ? 17'd1 : 17'd3; n_divacc = 8'd0; end
            if (h_step) n_steppend = 1'b1;
        end
        if (h_pc_we) n_pc = h_pc;
        if (h_instr_we) begin n_xword = h_instr; n_xpend = 1'b1; n_xhost = 1'b1; end
        if (h_crc_we) n_crc = h_crc & crc_mask;
        if (h_dptr_we) begin n_dptr = h_dptr; n_dend = 1'b0; n_dfresh = 1'b1; end

        pin_next = n_pin;
        oe_next  = n_oe;
    end

    // ------------------------------------------------------------ registers (R1: all reset)
    always @(posedge clk) begin
        if (!rst_n) begin
            r_en <= 1'b0; a_en <= 1'b0; r_pc <= 8'd0; a_pc <= 8'd0;
            r_x <= 32'd0; a_x <= 32'd0; r_y <= 32'd0; a_y <= 32'd0; r_isr <= 32'd0; a_isr <= 32'd0; r_osr <= 32'd0; a_osr <= 32'd0;
            r_isr_cnt <= 6'd0; a_isr_cnt <= 6'd0; r_osr_cnt <= 6'd32; a_osr_cnt <= 6'd32;
            r_dl <= 32'd0; a_dl <= 32'd0; r_pacc <= 8'd0; a_pacc <= 8'd0; r_stamp <= 32'd0; a_stamp <= 32'd0; r_snap <= 19'd0; a_snap <= 19'd0;
           
            r_dptr <= 10'd0; a_dptr <= 10'd0; r_dend <= 1'b0; a_dend <= 1'b0; r_dfresh <= 1'b0; a_dfresh <= 1'b0;
            r_crc <= 32'd0; a_crc <= 32'd0; r_delay <= 5'd0; a_delay <= 5'd0; r_stalled <= 1'b0; a_stalled <= 1'b0; r_irqarm <= 1'b0; a_irqarm <= 1'b0;
            r_xword <= 32'd0; a_xword <= 32'd0; r_xpend <= 1'b0; a_xpend <= 1'b0; r_xhost <= 1'b0; a_xhost <= 1'b0; r_steppend <= 1'b0; a_steppend <= 1'b0;
            r_timeout <= 1'b0; a_timeout <= 1'b0; r_stufferr <= 1'b0; a_stufferr <= 1'b0; r_stuffed <= 1'b0; a_stuffed <= 1'b0; r_stuffen <= 2'd0; a_stuffen <= 2'd0;
            r_txrun <= 4'd0; a_txrun <= 4'd0; r_rxrun <= 4'd0; a_rxrun <= 4'd0; r_txlast <= 1'b0; a_txlast <= 1'b0; r_rxlast <= 1'b0; a_rxlast <= 1'b0;
            r_pin <= 19'd0; a_pin <= 19'd0; r_oe <= 19'd0; a_oe <= 19'd0;
            r_divcnt <= SLOT2_RV ? 17'd1 : 17'd3; a_divcnt <= SLOT2_RV ? 17'd1 : 17'd3; r_divacc <= 8'd0; a_divacc <= 8'd0;
            b_en <= 1'b0; c_en <= 1'b0;
            b_pc <= 8'd0; c_pc <= 8'd0;
            b_x <= 32'd0; c_x <= 32'd0;
            b_y <= 32'd0; c_y <= 32'd0;
            b_isr <= 32'd0; c_isr <= 32'd0;
            b_osr <= 32'd0; c_osr <= 32'd0;
            b_isr_cnt <= 6'd0; c_isr_cnt <= 6'd0;
            b_osr_cnt <= 6'd32; c_osr_cnt <= 6'd32;
            b_dl <= 32'd0; c_dl <= 32'd0;
            b_pacc <= 8'd0; c_pacc <= 8'd0;
            b_stamp <= 32'd0; c_stamp <= 32'd0;
            b_snap <= 19'd0; c_snap <= 19'd0;
            b_dptr <= 10'd0; c_dptr <= 10'd0;
            b_dend <= 1'b0; c_dend <= 1'b0;
            b_crc <= 32'd0; c_crc <= 32'd0;
            b_delay <= 5'd0; c_delay <= 5'd0;
            b_stalled <= 1'b0; c_stalled <= 1'b0;
            b_irqarm <= 1'b0; c_irqarm <= 1'b0;
            b_xword <= 32'd0; c_xword <= 32'd0;
            b_xpend <= 1'b0; c_xpend <= 1'b0;
            b_xhost <= 1'b0; c_xhost <= 1'b0;
            b_steppend <= 1'b0; c_steppend <= 1'b0;
            b_timeout <= 1'b0; c_timeout <= 1'b0;
            b_stufferr <= 1'b0; c_stufferr <= 1'b0;
            b_stuffed <= 1'b0; c_stuffed <= 1'b0;
            b_stuffen <= 2'd0; c_stuffen <= 2'd0;
            b_txrun <= 4'd0; c_txrun <= 4'd0;
            b_rxrun <= 4'd0; c_rxrun <= 4'd0;
            b_txlast <= 1'b0; c_txlast <= 1'b0;
            b_rxlast <= 1'b0; c_rxlast <= 1'b0;
            b_pin <= 19'd0; c_pin <= 19'd0;
            b_oe <= 19'd0; c_oe <= 19'd0;
            b_divcnt <= SLOT2_RV ? 17'd1 : 17'd3; c_divcnt <= SLOT2_RV ? 17'd1 : 17'd3;
            b_divacc <= 8'd0; c_divacc <= 8'd0;
        end else begin
            a_en <= slot2 ? n_en : c_en; r_en <= a_en;
            a_pc <= slot2 ? n_pc : c_pc; r_pc <= a_pc;
            a_x <= slot2 ? n_x : c_x; r_x <= a_x;
            a_y <= slot2 ? n_y : c_y; r_y <= a_y;
            a_isr <= slot2 ? n_isr : c_isr; r_isr <= a_isr;
            a_osr <= slot2 ? n_osr : c_osr; r_osr <= a_osr;
            a_isr_cnt <= slot2 ? n_isr_cnt : c_isr_cnt; r_isr_cnt <= a_isr_cnt;
            a_osr_cnt <= slot2 ? n_osr_cnt : c_osr_cnt; r_osr_cnt <= a_osr_cnt;
            a_dl <= slot2 ? n_dl : c_dl; r_dl <= a_dl;
            a_pacc <= slot2 ? n_pacc : c_pacc; r_pacc <= a_pacc;
            a_stamp <= slot2 ? n_stamp : c_stamp; r_stamp <= a_stamp;
            a_snap <= slot2 ? n_snap : c_snap; r_snap <= a_snap;
            a_dptr <= slot2 ? n_dptr : c_dptr; r_dptr <= a_dptr;
            a_dend <= slot2 ? n_dend : c_dend; r_dend <= a_dend;
            a_dfresh <= slot2 ? n_dfresh : 1'b0; r_dfresh <= a_dfresh;
            a_crc <= slot2 ? n_crc : c_crc; r_crc <= a_crc;
            a_delay <= slot2 ? n_delay : c_delay; r_delay <= a_delay;
            a_stalled <= slot2 ? n_stalled : c_stalled; r_stalled <= a_stalled;
            a_irqarm <= slot2 ? n_irqarm : c_irqarm; r_irqarm <= a_irqarm;
            a_xword <= slot2 ? n_xword : c_xword; r_xword <= a_xword;
            a_xpend <= slot2 ? n_xpend : c_xpend; r_xpend <= a_xpend;
            a_xhost <= slot2 ? n_xhost : c_xhost; r_xhost <= a_xhost;
            a_steppend <= slot2 ? n_steppend : c_steppend; r_steppend <= a_steppend;
            a_timeout <= slot2 ? n_timeout : c_timeout; r_timeout <= a_timeout;
            a_stufferr <= slot2 ? n_stufferr : c_stufferr; r_stufferr <= a_stufferr;
            a_stuffed <= slot2 ? n_stuffed : c_stuffed; r_stuffed <= a_stuffed;
            a_stuffen <= slot2 ? n_stuffen : c_stuffen; r_stuffen <= a_stuffen;
            a_txrun <= slot2 ? n_txrun : c_txrun; r_txrun <= a_txrun;
            a_rxrun <= slot2 ? n_rxrun : c_rxrun; r_rxrun <= a_rxrun;
            a_txlast <= slot2 ? n_txlast : c_txlast; r_txlast <= a_txlast;
            a_rxlast <= slot2 ? n_rxlast : c_rxlast; r_rxlast <= a_rxlast;
            a_pin <= slot2 ? n_pin : c_pin; r_pin <= a_pin;
            a_oe <= slot2 ? n_oe : c_oe; r_oe <= a_oe;
            a_divcnt <= slot2 ? n_divcnt : c_divcnt; r_divcnt <= a_divcnt;
            a_divacc <= slot2 ? n_divacc : c_divacc; r_divacc <= a_divacc;
            if (!slot2) begin
                b_en <= n_en; c_en <= b_en;
                b_pc <= n_pc; c_pc <= b_pc;
                b_x <= n_x; c_x <= b_x;
                b_y <= n_y; c_y <= b_y;
                b_isr <= n_isr; c_isr <= b_isr;
                b_osr <= n_osr; c_osr <= b_osr;
                b_isr_cnt <= n_isr_cnt; c_isr_cnt <= b_isr_cnt;
                b_osr_cnt <= n_osr_cnt; c_osr_cnt <= b_osr_cnt;
                b_dl <= n_dl; c_dl <= b_dl;
                b_pacc <= n_pacc; c_pacc <= b_pacc;
                b_stamp <= n_stamp; c_stamp <= b_stamp;
                b_snap <= n_snap; c_snap <= b_snap;
                b_dptr <= n_dptr; c_dptr <= b_dptr;
                b_dend <= n_dend; c_dend <= b_dend;
                b_crc <= n_crc; c_crc <= b_crc;
                b_delay <= n_delay; c_delay <= b_delay;
                b_stalled <= n_stalled; c_stalled <= b_stalled;
                b_irqarm <= n_irqarm; c_irqarm <= b_irqarm;
                b_xword <= n_xword; c_xword <= b_xword;
                b_xpend <= n_xpend; c_xpend <= b_xpend;
                b_xhost <= n_xhost; c_xhost <= b_xhost;
                b_steppend <= n_steppend; c_steppend <= b_steppend;
                b_timeout <= n_timeout; c_timeout <= b_timeout;
                b_stufferr <= n_stufferr; c_stufferr <= b_stufferr;
                b_stuffed <= n_stuffed; c_stuffed <= b_stuffed;
                b_stuffen <= n_stuffen; c_stuffen <= b_stuffen;
                b_txrun <= n_txrun; c_txrun <= b_txrun;
                b_rxrun <= n_rxrun; c_rxrun <= b_rxrun;
                b_txlast <= n_txlast; c_txlast <= b_txlast;
                b_rxlast <= n_rxlast; c_rxlast <= b_rxlast;
                b_pin <= n_pin; c_pin <= b_pin;
                b_oe <= n_oe; c_oe <= b_oe;
                b_divcnt <= n_divcnt; c_divcnt <= b_divcnt;
                b_divacc <= n_divacc; c_divacc <= b_divacc;
            end
        end
    end

    // ------------------------------------------------------------ outputs
    assign a_pc_o = a_pc; assign a_dptr_o = a_dptr; assign a_pin_o = a_pin; assign a_oe_o = a_oe;
    assign a_en_o = a_en; assign a_x_o = a_x; assign a_y_o = a_y; assign a_isr_o = a_isr;
    assign a_osr_o = a_osr; assign a_dl_o = a_dl; assign a_stamp_o = a_stamp; assign a_crc_o = a_crc;
    assign a_snap_o = a_snap;
    wire [1:0] aph = (a_delay != 5'd0) ? 2'd2 : (a_stalled ? 2'd1 : 2'd0);
    assign a_dbg_o = {a_dend, a_en, a_xpend, a_rxrun, a_txrun, a_stufferr, a_timeout,
                      a_delay, aph, a_osr_cnt, a_isr_cnt};
    assign b_pc_o = b_pc; assign b_dptr_o = b_dptr; assign b_pin_o = b_pin; assign b_oe_o = b_oe;
    assign b_en_o = b_en; assign b_x_o = b_x; assign b_y_o = b_y; assign b_isr_o = b_isr;
    assign b_osr_o = b_osr; assign b_dl_o = b_dl; assign b_stamp_o = b_stamp; assign b_crc_o = b_crc;
    assign b_snap_o = b_snap;
    wire [1:0] bph = (b_delay != 5'd0) ? 2'd2 : (b_stalled ? 2'd1 : 2'd0);
    assign b_dbg_o = {b_dend, b_en, b_xpend, b_rxrun, b_txrun, b_stufferr, b_timeout,
                      b_delay, bph, b_osr_cnt, b_isr_cnt};
    assign c_pc_o = c_pc; assign c_dptr_o = c_dptr; assign c_pin_o = c_pin; assign c_oe_o = c_oe;
    assign c_en_o = c_en; assign c_x_o = c_x; assign c_y_o = c_y; assign c_isr_o = c_isr;
    assign c_osr_o = c_osr; assign c_dl_o = c_dl; assign c_stamp_o = c_stamp; assign c_crc_o = c_crc;
    assign c_snap_o = c_snap;
    wire [1:0] cph = (c_delay != 5'd0) ? 2'd2 : (c_stalled ? 2'd1 : 2'd0);
    assign c_dbg_o = {c_dend, c_en, c_xpend, c_rxrun, c_txrun, c_stufferr, c_timeout,
                      c_delay, cph, c_osr_cnt, c_isr_cnt};
    assign pc_o       = r_pc;
    assign fetch_addr = n_pc;
    assign dmem_addr  = r_dptr;
    assign dmem_next  = n_dptr;
    assign pin_q      = r_pin;
    assign oe_q       = r_oe;
    assign enabled_o  = r_en;
    assign x_o = r_x; assign y_o = r_y; assign isr_o = r_isr; assign osr_o = r_osr;
    assign dl_o = r_dl; assign stamp_o = r_stamp; assign crc_o = r_crc;
    assign snap_o = r_snap;
    wire [1:0] phase = (r_delay != 5'd0) ? 2'd2 : (r_stalled ? 2'd1 : 2'd0);
    assign dbgstat_o = {r_dend, r_en, r_xpend, r_rxrun, r_txrun, r_stufferr, r_timeout,
                        r_delay, phase, r_osr_cnt, r_isr_cnt};

    // config bits this block does not use (FJOIN goes to the FIFO; reserved bits)
    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_ok = &{1'b0, cfg_clkdiv[7:0], cfg_execctrl[31:26], cfg_shiftctrl[1], cfg_shiftctrl[31:20],
                       cfg_shiftctrl[17:16], cfg_pinctrl[31:30], dl_d[30:0], r_xword, r_xhost, r_dfresh, r_timeout,
                       cfg1_execctrl, cfg1_shiftctrl};
    /* verilator lint_on UNUSEDSIGNAL */
endmodule

// R13 CRC step over the bits an IN or OUT moves (1..8). Its own module, kept through
// synthesis: Yosys otherwise shares the shifters in here with others in the engine and
// selects between them with the stall logic, which puts that logic in front of the CRC.
/* verilator lint_off DECLFILENAME */
(* keep_hierarchy *)
module crc_unit (
    input  wire [31:0] crc,
    input  wire [31:0] poly,
    input  wire [4:0]  wm1,            // width - 1
    input  wire        msb,
    input  wire        is_out,         // OUT, else IN
    input  wire [5:0]  n,              // bits moved
    input  wire        in_right,
    input  wire        out_right,
    input  wire        srcpins,        // IN PINS, else src8
    input  wire [18:0] gpio,
    input  wire [4:0]  in_base,
    input  wire [7:0]  src8,
    input  wire [31:0] osrw,
    output wire [31:0] nxt
);
    wire [31:0] crc_mask = 32'hFFFF_FFFF >> (5'd31 - wm1);
    wire [63:0] gpio2    = {2{13'd0, gpio}};
    wire [7:0]  pins     = gpio2[{1'b0, in_base} +: 8];
    /* verilator lint_off UNUSEDSIGNAL */            // only the low 8 bits: n is 1..8 here
    wire [31:0] out_l    = osrw >> (6'd32 - n);
    /* verilator lint_on UNUSEDSIGNAL */
    wire        right    = is_out ? out_right : in_right;
    wire [7:0]  d        = !is_out ? (srcpins ? pins : src8) : out_right ? osrw[7:0] : out_l[7:0];

    function [31:0] rev32(input [31:0] v);
        integer i;
        for (i = 0; i < 32; i = i + 1) rev32[i] = v[31 - i];
    endfunction

    // R13: up to 8 bits (R7), fed in transmission order (right shift: bit 0 first).
    // One datapath for both rules: the W-bit register is aligned so its tap is
    // always bit 31 and every step is a left shift. MSB rule: shift it up by
    // 32 - W. LSB rule: bit-reverse it (bit 0 becomes bit 31, `>> 1` becomes
    // `<< 1`). The poly is aligned the same way, so no step needs the width mask.
    wire [4:0]  crc_sh = 5'd31 - wm1;                          // 32 - W
    wire [31:0] crc_pl = msb ? (poly << crc_sh) : rev32(poly & crc_mask);

    // (config comes in as arguments: always @* does not watch signals read inside a
    // function, and here the config changes engine every clk)
    function [31:0] crc_feed(input [31:0] c_in, input [7:0] data, input [5:0] cnt, input rt,
                             input top, input [4:0] sh, input [31:0] pl);
        integer k;
        reg [31:0] cl;
        reg [7:0]  bs, d8;
        reg        fb;
        begin
            d8 = data << (4'd8 - cnt[3:0]);                    // left order: bit n-1 first
            for (k = 0; k < 8; k = k + 1) bs[k] = rt ? data[k] : d8[7 - k];
            cl = top ? (c_in << sh) : rev32(c_in);
            for (k = 0; k < 8; k = k + 1) begin
                if (k < cnt) begin
                    fb = cl[31] ^ bs[k];
                    cl = (cl << 1) ^ (fb ? pl : 32'd0);
                end
            end
            crc_feed = top ? (cl >> sh) : rev32(cl);
        end
    endfunction

    assign nxt = crc_feed(crc, d, n, right, msb, crc_sh, crc_pl);
endmodule

`default_nettype wire
