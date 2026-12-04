// engine_off.v: DIAGNOSTIC ONLY (branch diag-2eng): an engine slot with every output 0.
`default_nettype none
/* verilator lint_off UNUSEDSIGNAL */
/* verilator lint_off UNUSEDPARAM */
module engine_off #(
    parameter [1:0] ID = 2'd0
) (
    input  wire        clk,
    input  wire        rst_n,
    // ---- configuration (docs/regmap.md, engine block k = 0..12)
    input  wire [31:0] cfg_clkdiv,
    input  wire [31:0] cfg_execctrl,
    input  wire [31:0] cfg_shiftctrl,
    input  wire [31:0] cfg_pinctrl,
    input  wire [7:0]  cfg_crccfg,
    input  wire [31:0] cfg_crcpoly,
    input  wire [4:0]  cfg_stuffctrl,
    input  wire [18:0] cfg_patmask,
    input  wire [18:0] cfg_patval,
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
    output wire         tx_pop,
    input  wire        push_full,      // RX FIFO, or engine e+1's TX FIFO when chained
    output wire         push,
    output wire  [31:0] push_data,
    output wire         rxovf,
    // ---- IRQ flags
    output wire  [7:0]  irq_set,
    output wire  [7:0]  irq_clr,
    // ---- data memory (R36)
    input  wire [1:0]  dmem_busy,      // host accessed bank b in the previous cycle
    input  wire [31:0] dmem_rdata,     // DMEM[DPTR]
    output wire         dmem_we,
    output wire [9:0]  dmem_addr,      // DPTR (push writes here)
    output wire [9:0]  dmem_next,      // DPTR in the next cycle (the SRAM reads it at the edge)
    output wire  [31:0] dmem_wdata,
    // ---- pins
    output wire  [18:0] pin_next,       // the output flops capture the owner-muxed next value
    output wire  [18:0] oe_next,
    output wire [18:0] pin_q,
    output wire [18:0] oe_q,
    // ---- state for the register read mux and debug (regmap)
    output wire        enabled_o,
    output wire [31:0] x_o, y_o, isr_o, osr_o, dl_o, stamp_o, crc_o, mstamp_o,
    output wire [18:0] snap_o,
    output wire [9:0]  dptr_o,
    output wire [31:0] dbgstat_o
);
    assign pc_o = 0;
    assign fetch_addr = 0;
    assign tx_pop = 0;
    assign push = 0;
    assign push_data = 0;
    assign rxovf = 0;
    assign irq_set = 0;
    assign irq_clr = 0;
    assign dmem_we = 0;
    assign dmem_addr = 0;
    assign dmem_next = 0;
    assign dmem_wdata = 0;
    assign pin_next = 0;
    assign oe_next = 0;
    assign pin_q = 0;
    assign oe_q = 0;
    assign enabled_o = 0;
    assign x_o = 0;
    assign y_o = 0;
    assign isr_o = 0;
    assign osr_o = 0;
    assign dl_o = 0;
    assign stamp_o = 0;
    assign crc_o = 0;
    assign mstamp_o = 0;
    assign snap_o = 0;
    assign dptr_o = 0;
    assign dbgstat_o = 0;
endmodule
`default_nettype wire
