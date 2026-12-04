// Black box of the IHP SRAM macro RM_IHPSG13_1P_64x16_c2 (64 x 16, one port),
// for lint and synthesis. Simulation defines SIM and uses the PDK behavioral
// model instead (asic/t6_skeleton/test/ihp_sram, IHP-Open-PDK 89d42ee6).
// Inputs are sampled at the rising edge of A_CLK; A_DOUT is registered and
// holds its value until the next read. A_DLY must be tied to 1.
`ifndef SIM
/* verilator lint_off UNUSEDSIGNAL */
/* verilator lint_off UNDRIVEN */
(* blackbox *)
module RM_IHPSG13_1P_64x16_c2 (
    input  wire        A_CLK,
    input  wire        A_MEN,
    input  wire        A_WEN,
    input  wire        A_REN,
    input  wire  [5:0] A_ADDR,
    input  wire [15:0] A_DIN,
    input  wire        A_DLY,
    output wire [15:0] A_DOUT
);
endmodule
/* verilator lint_on UNDRIVEN */
/* verilator lint_on UNUSEDSIGNAL */
`endif
