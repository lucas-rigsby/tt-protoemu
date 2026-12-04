# IHP SRAM behavioral models (vendored)

Unmodified copies of `ihp-sg13g2/libs.ref/sg13g2_sram/verilog/` (which
`ihp-sg13cmos5l/libs.ref/sg13cmos5l_sram` links to) from IHP-Open-PDK commit
`89d42ee6d2fd9b50b86a1aada6fee6673c3e6008` (2026-10-16), the snapshot the
Tiny Tapeout `ttihp27a` precheck pins. Apache-2.0, "Copyright 2023/2025 IHP PDK
Authors". The cocotb test compiles them with `-DSIM -DFUNCTIONAL`, so CI needs
no PDK checkout for RTL simulation. Refresh them when the PDK pin changes.

| File | Used by |
|------|---------|
| `RM_IHPSG13_1P_64x16_c2.v` | IMEM, 8 instances |
| `RM_IHPSG13_1P_core_behavioral.v` | core model of the 64x16 (`SRAM_1P_behavioral`) |
| `RM_IHPSG13_1P_512x32_c2_bm_bist.v` | DMEM, 2 instances |
| `RM_IHPSG13_1P_core_behavioral_bm_bist.v` | core model of the 512x32 |
