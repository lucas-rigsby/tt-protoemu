# How the final layout was made

The final layout is **o26**. GitHub's 6 h job limit is too short for it, so it was
hardened on a Mac with LibreLane 3.1.0.dev4 and IHP PDK 89d42ee6. The scripts
expect one folder per layout in `~/eda/tt-local`.

1. **o21:** the full flow with `src/config.json`. Meets timing, but 755 routing
   errors remain, nearly all in one 24 x 39 um box around a chain of 48 needless
   buffers.
2. **o25:** `eco1_cut_chain.py` cuts the chain (`chain.txt`) and removes the wires
   of the nets around it (`nets.txt`); `route.tcl` routes only those. 0 errors.
3. **o26:** `eco2_hold_antenna.py` adds 4 delay cells and 1 antenna diode, and
   `route.tcl` routes the 9 nets involved. 0 errors.
4. **Signoff:** `ecosign.sh` runs the rest of the flow on the repaired route
   (extraction, timing, LVS, GDS), `drcsplit.sh` the foundry deck in three parallel
   parts, `precheck.sh <dir> nodrc` the other Tiny Tapeout checks. `conn.py` and
   `openpins.py` look for shorts, opens and unconnected inputs.

| Check | o26, 2026-12-30 |
|---|---|
| Routing, antenna | 0, 0 |
| Clock period, extracted | 19.95 ns slow, 12.81 typical, 8.78 fast |
| Setup, hold violations | 0, 0 (worst hold slack 0.008 ns, fast corner) |
| LVS | Circuits match uniquely |
| Foundry KLayout deck | 0 violations, 333 rules |
| Tiny Tapeout precheck | all other checks pass |
| Gate-level tests | 4/4 (zero-delay models) |

Known and accepted by the flow: 185 slew and 1 capacitance violations in the slow
corner. The worst slew is 1.54 times the library limit, on an IMEM SRAM address
pin, so timing there is extrapolated beyond the library's tables. Magic reports
296 overlaps between power stripes and the SRAM macros' abstract outlines; the
foundry deck and LVS check the real shapes and are clean.

GDS SHA-256: `f51d9ed6523c0ca434f08f5eafb95de992d6a747650c15f59dc732f88b4a5f5e`
