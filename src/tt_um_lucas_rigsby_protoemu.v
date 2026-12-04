// tt_um_lucas_rigsby_protoemu.v: Tiny Tapeout top level (docs/spec.md pin
// assignment). The reset synchronizer, the host SPI link and the core.
//
//   ui_in[0]   HOST_SCK      uo_out[0]   HOST_MISO
//   ui_in[1]   HOST_CS_n     uo_out[1]   HOST_IRQ
//   ui_in[2]   HOST_MOSI     uo_out[7:2] GPIO8-13 (output only)
//   ui_in[7:3] GPIO14-18 (input only)
//   uio[7:0]   GPIO0-7 (bidirectional)
//
// Every output is a flop: MISO is host_spi's shift register, HOST_IRQ and the
// GPIO outputs and enables are core's output flops (R10, R11, P2).
`default_nettype none

module tt_um_lucas_rigsby_protoemu #(
    parameter FLOP_MEM = 0               // 1: flip-flop IMEM/DMEM (R3 build option)
) (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);
    wire rstn;
    rst_sync u_rst (.clk(clk), .rst_n(rst_n), .rst_core_n(rstn));

    wire        reg_we, imem_we, imem_re, dmem_hwe, dmem_hre, h_txpush, h_rxpop, h_rxunf, h_rx_empty;
    wire [7:0]  reg_addr, imem_addr;
    wire [9:0]  dmem_haddr;
    wire [31:0] reg_wdata, reg_rdata, imem_wdata, imem_rdata, dmem_hwdata, dmem_hrdata;
    wire [31:0] h_txpush_data, h_rxpop_data;
    wire [1:0]  h_txpush_e, h_rxpop_e;
    wire        miso, host_irq;
    wire [18:0] gpio_out, gpio_oe;

    host_spi u_spi (
        .clk(clk), .rst_n(rstn),
        .sck(ui_in[0]), .cs_n(ui_in[1]), .mosi(ui_in[2]), .miso(miso),
        .reg_we(reg_we), .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_rdata(reg_rdata),
        .imem_we(imem_we), .imem_re(imem_re), .imem_addr(imem_addr),
        .imem_wdata(imem_wdata), .imem_rdata(imem_rdata),
        .dmem_hwe(dmem_hwe), .dmem_hre(dmem_hre), .dmem_haddr(dmem_haddr),
        .dmem_hwdata(dmem_hwdata), .dmem_hrdata(dmem_hrdata),
        .h_txpush(h_txpush), .h_txpush_e(h_txpush_e), .h_txpush_data(h_txpush_data),
        .h_rxpop(h_rxpop), .h_rxunf(h_rxunf), .h_rxpop_e(h_rxpop_e),
        .h_rxpop_data(h_rxpop_data), .h_rx_empty(h_rx_empty)
    );

    core #(.FLOP_MEM(FLOP_MEM)) u_core (
        .clk(clk), .rst_n(rstn),
        .pad_in({ui_in[7:3], 6'd0, uio_in}),     // GPIO8-13 are outputs: read as 0
        .gpio_out(gpio_out), .gpio_oe(gpio_oe), .host_irq(host_irq),
        .reg_we(reg_we), .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_rdata(reg_rdata),
        .imem_we(imem_we), .imem_re(imem_re), .imem_addr(imem_addr),
        .imem_wdata(imem_wdata), .imem_rdata(imem_rdata),
        .dmem_hwe(dmem_hwe), .dmem_hre(dmem_hre), .dmem_haddr(dmem_haddr),
        .dmem_hwdata(dmem_hwdata), .dmem_hrdata(dmem_hrdata),
        .h_txpush(h_txpush), .h_txpush_e(h_txpush_e), .h_txpush_data(h_txpush_data),
        .h_rxpop(h_rxpop), .h_rxunf(h_rxunf), .h_rxpop_e(h_rxpop_e),
        .h_rxpop_data(h_rxpop_data), .h_rx_empty(h_rx_empty)
    );

    assign uo_out  = {gpio_out[13:8], host_irq, miso};
    assign uio_out = gpio_out[7:0];
    assign uio_oe  = gpio_oe[7:0];

    // GPIO14-18 are input only; ena is always 1 on the shuttle
    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_ok = &{1'b0, ena, gpio_out[18:14], gpio_oe[18:8]};
    /* verilator lint_on UNUSEDSIGNAL */
endmodule

`default_nettype wire
