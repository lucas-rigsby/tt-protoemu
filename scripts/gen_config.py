#!/usr/bin/env python3
"""
Write src/config.json for the protocol emulator (trial hardening of the full
chip): the Tiny Tapeout template settings, the 10 SRAM macros at the T6
skeleton's fixed locations (asic/t6_skeleton, routed and precheck-clean), their power connections and routing
obstructions, and the custom steps of librelane_plugin_t6.py. The placement
table below is the single source of the macro positions.

    python3 scripts/gen_config.py        (from the project root)

Geometry (tile 1724.16 x 710.64 um, core x 2.88..1721.28, y 3.78..706.86, the
Metal4 signal pins in the top-left corner at x 29.8..191.0):
  * every macro x is 3.36 + 44.96 k: the IHP 1P macros share their left
    array's power-column pitch (11.24 um, 4 per tile-stripe pitch of 44.96), so
    the tile stripes land on their VDD!/VSS! columns, as in PRISM;
  * every macro y is a multiple of the 3.78 um row height;
  * macros sharing an x are the same type, so the full-height stripes drawn on
    one macro's columns run on the same columns of the others;
  * pins are on one long edge (Metal2) and every pin edge faces a wide open
    area. (First layout: each bank's lo/hi pair faced each other across a 41 um
    channel, two columns of four; detailed routing never converged, about
    1200-6000 Metal2/Metal3 shorts after 50 iterations, see docs/t6_skeleton.md.)
"""
import json
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

M64 = "RM_IHPSG13_1P_64x16_c2"          # 236.80 x 64.36 um
M512 = "RM_IHPSG13_1P_512x32_c2_bm_bist"  # 416.64 x 191.34 um
SIZE = {M64: (236.80, 64.36), M512: (416.64, 191.34)}
ROW = 3.78


def col(k):
    return round(3.36 + 44.96 * k, 2)


def row(k):
    return round(ROW * k, 2)


# instance: (macro, x, y, orientation)
PLACEMENT = {
    # DMEM: PRISM's placement of the same two macros, flush left
    "u_core.u_dmem.u_bank0.g_sram.u_mem": (M512, col(28), row(1), "FS"),    # x 1262.24..1678.88, y 3.78..195.12, pins on top
    "u_core.u_dmem.u_bank1.g_sram.u_mem": (M512, col(28), row(135), "N"),    # y 510.30..701.64, pins at the bottom
    # IMEM: bank b's lo macro in the bottom row (FS, pins up at y 68.14) and its
    # hi macro straight above it against the top edge (N, pins down at y 638.82),
    # so the logic between the rows is one open region 571 um tall. (Trial runs
    # 1-D had the hi row at y 302.40: a 1046 um wall of M2-M4 obstructions across
    # the middle of the logic area, which pushed the routing onto Metal3, the one
    # horizontal signal layer: 127 % of capacity in the 2-engine diagnostic.) x = 3.36 + 134.88 m is
    # the phase of the 44.96 um grid that puts the most 64x16 pins on Metal2
    # tracks (15 of 43 stay off-grid at any x; the 512x32 has the same pattern).
    "u_core.u_imem.u_bank0.g_sram.u_lo": (M64, col(4), row(1), "FS"),    # x 542.88..779.68
    "u_core.u_imem.u_bank0.g_sram.u_hi": (M64, col(4), row(169), "N"),    # y 638.82..703.18
    "u_core.u_imem.u_bank1.g_sram.u_lo": (M64, col(10), row(1), "FS"),    # x 812.64..1049.44
    "u_core.u_imem.u_bank1.g_sram.u_hi": (M64, col(10), row(169), "N"),
    "u_core.u_imem.u_bank2.g_sram.u_lo": (M64, col(16), row(1), "FS"),    # x 1082.40..1319.20
    "u_core.u_imem.u_bank2.g_sram.u_hi": (M64, col(16), row(169), "N"),
    "u_core.u_imem.u_bank3.g_sram.u_lo": (M64, col(22), row(1), "FS"),    # x 1352.16..1588.96
    "u_core.u_imem.u_bank3.g_sram.u_hi": (M64, col(22), row(169), "N"),
}

PIN_EDGE = 2.6   # obstruction stops this far short of the pin edge (PRISM)


def macros():
    out = {}
    for m in (M64, M512):
        out[m] = {
            "gds": [f"dir::../macros/gds/{m}.gds"],
            "lef": [f"dir::../macros/lef/{m}.lef"],
            "spice": [f"dir::../macros/cdl/{m}.cdl"],
            "nl": [],
            "spef": {},
            "lib": {
                "nom_typ_1p20V_25C": [f"dir::../macros/lib/{m}_typ_1p20V_25C.lib"],
                # the macros are characterized at -55 C, the flow's fast corner is -40 C
                "nom_fast_1p32V_m40C": [f"dir::../macros/lib/{m}_fast_1p32V_m55C.lib"],
                "nom_slow_1p08V_125C": [f"dir::../macros/lib/{m}_slow_1p08V_125C.lib"],
            },
            "instances": {},
        }
    for inst, (m, x, y, o) in PLACEMENT.items():
        out[m]["instances"][inst] = {"location": [x, y], "orientation": o}
    return out


def obstructions():
    obs = []
    for inst, (m, x, y, o) in PLACEMENT.items():
        w, h = SIZE[m]
        y0, y1 = (y, y + h - PIN_EDGE) if o == "FS" else (y + PIN_EDGE, y + h)
        for layer in ("Metal2", "Metal3", "Metal4"):
            obs.append(f"{layer} {x:.2f} {y0:.2f} {x + w:.2f} {y1:.2f}")
    return obs


def check():
    boxes = []
    for inst, (m, x, y, o) in PLACEMENT.items():
        w, h = SIZE[m]
        assert x >= 2.88 and x + w <= 1721.28 and y >= 3.78 and y + h <= 706.86, inst
        boxes.append((inst, m, x, y, x + w, y + h))
    for i, a in enumerate(boxes):
        for b in boxes[i + 1:]:
            if a[2] < b[4] and b[2] < a[4]:     # x ranges overlap
                assert a[1] == b[1] and a[2] == b[2], f"{a[0]} and {b[0]} share x but not columns"
                assert a[5] <= b[3] or b[5] <= a[3], f"{a[0]} overlaps {b[0]}"


C = "//"
CONFIG = {
    "meta": {
        "flow": "Classic",
        "substituting_steps": {
            "+OpenROAD.GeneratePDN": "Project.ExtendPowerStripes",
            "+OpenROAD.ResizerTimingPostCTS": "Project.DiodesOnSramPins",
        },
    },
    "//gen": "GENERATED by scripts/gen_config.py: edit that file, not this one.",

    "//timing": "Trial run: the 50 MHz spec clock (T1). The 55 MHz margin target comes once the design routes.",
    "CLOCK_PERIOD": 20,
    "CLOCK_PORT": "clk",
    "//synth": "Area-oriented mapping. The default DELAY 4 script ends in ABC 'buffer -c -N 8' plus upsizing, which buffered every high-fanout net before placement: 1.29 mm2 of cells (0.46 mm2 of buffers), 157 % utilization (trial run 2). OpenROAD repairs fanout and slew after placement instead.",
    "SYNTH_STRATEGY": "AREA 0",
    "PNR_CORNERS": ["nom_typ_1p20V_25C", "nom_slow_1p08V_125C", "nom_fast_1p32V_m40C"],
    "//density": "Synthesis estimates the logic at about 76 % of the core left after the macros (docs/microarch.md, area); global placement needs a target density above the design's utilization",
    "PL_TARGET_DENSITY_PCT": 70,
    "//setup": "Just below zero, not the default 0.05: a latch that borrows time has a slack of exactly 0, so with a positive margin post-CTS repair never ends (run 48437810705 met timing at iteration 370, then looped for 5.6 h)",
    "//capacity": "Metal1 carries signals and no capacity is held back: the only settings that bring global routing close to converging (docs/microarch.md, capacity runs)",
    "RT_MIN_LAYER": "Metal1",
    "GRT_ADJUSTMENT": 0,
    "PL_RESIZER_SETUP_SLACK_MARGIN": -0.001,
    "GRT_RESIZER_SETUP_SLACK_MARGIN": -0.001,
    "//ndr": "No double spacing on clock nets. With it, global routing of a congested design reruns all 50 iterations each time it drops the rule on a few nets (run 48484783767: 4 full rounds of ~26 min, no congestion report before the job limit)",
    "CTS_APPLY_NDR": "none",
    "//hold": "0.03, was 0.1: hold repair added ~48 000 um2 of buffers (run 48484783767). STA already charges 0.25 ns of clock uncertainty to hold",
    "PL_RESIZER_HOLD_SLACK_MARGIN": 0.03,
    "GRT_RESIZER_HOLD_SLACK_MARGIN": 0.05,
    "MAX_TRANSITION_CONSTRAINT": 0.75,
    "//fanout": "16, not 8: at 8 the pre-CTS repair inserted 87 000 um2 of buffers (trial run 3), mostly on nets with ample slack at 20 ns",
    "MAX_FANOUT_CONSTRAINT": 16,
    "//repair": "Repair the design again on global-route parasitics (T6 run 3 left slew/cap violations without it)",
    "RUN_POST_GRT_DESIGN_REPAIR": True,

    "RUN_LINTER": 1,
    "LINTER_INCLUDE_PDK_MODELS": 1,
    "//sim": "SIM stays undefined so src/RM_IHPSG13_*.v give synthesis and lint the macro black boxes",

    "//pdn": "Single-layer Metal4 tile PDN on PRISM's grid: a VPWR/VGND pair (2.1 um, 3.52 um apart) every 44.96 um lands on a VDD!/VSS! column pair of the SRAM arrays. src/pdn_cfg.tcl drops LibreLane's per-macro grid; Project.ExtendPowerStripes (Tiny Tapeout's official step from ttihp-cmos5l-sram-example, librelane_plugin_sram_pdn.py) powers the macros.",
    "PDN_MULTILAYER": 0,
    "PDN_VPITCH": 44.96,
    "PDN_VWIDTH": 2.1,
    "PDN_VSPACING": 3.52,
    "PDN_VOFFSET": 6.15,
    "PDN_CFG": "dir::pdn_cfg.tcl",
    "ERROR_ON_PDN_VIOLATIONS": 0,
    "//pdnv": "pdngen's connectivity check runs before Project.ExtendPowerStripes connects the macro pins; LVS is the verdict",
    "EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER": True,
    "PDN_MACRO_CONNECTIONS": [line for inst in PLACEMENT
                              for line in (f"{inst} VPWR VGND VDD! VSS!", f"{inst} VPWR VGND VDDARRAY! VSS!")],

    "//macros": "Fixed placement from scripts/gen_config.py PLACEMENT; macro views vendored from IHP-Open-PDK 89d42ee6 in macros/",
    "MACROS": None,
    "FP_MACRO_HORIZONTAL_HALO": 2.0,
    "FP_MACRO_VERTICAL_HALO": 0.48,
    "ROUTING_OBSTRUCTIONS": None,

    "//antenna": "The SRAM LEFs have no antenna data: Project.DiodesOnSramPins puts a diode on every SRAM input pin; rule-based repair stays on for the rest",
    "DIODE_CELL": "sg13cmos5l_antennanp/A",
    "RUN_HEURISTIC_DIODE_INSERTION": 0,
    "RUN_ANTENNA_REPAIR": 1,
    "//drt": "Bounded detailed routing with a DRC report every 4 iterations, so a run that does not converge fails inside the 6-hour job limit with its reports uploaded",
    "DRT_OPT_ITERS": 40,
    "DRT_SAVE_DRC_REPORT_ITERS": 4,
    "DRT_ANTENNA_REPAIR_ITERS": 6,
    "DIODE_PADDING": 2,

    "//drc": "Magic DRC has no notion of the SRAM bit cells. KLayout DRC is off as in the TT template: the full CMOS5L deck over ten SRAM GDS cells is too slow for the 2-core runner (first run: no result after 4.5 h); the precheck runs the TT DRC on the final GDS. Illegal-overlap check waived: Magic extracts the SRAM from its LEF abstract, whose Metal4 OBS includes a bar at the VDD!/VDDARRAY! column break that the stripes cross (PRISM: 22 such spots, all on VDD columns, KLayout DRC and LVS clean).",
    "RUN_MAGIC_DRC": 0,
    "RUN_KLAYOUT_DRC": 0,
    "ERROR_ON_ILLEGAL_OVERLAPS": 0,
    "RUN_KLAYOUT_XOR": 0,

    "//tt": "Tiny Tapeout template settings below, unchanged",
    "DESIGN_REPAIR_BUFFER_OUTPUT_PORTS": 0,
    "TOP_MARGIN_MULT": 1,
    "BOTTOM_MARGIN_MULT": 1,
    "LEFT_MARGIN_MULT": 6,
    "RIGHT_MARGIN_MULT": 6,
    "FP_SIZING": "absolute",
    "GRT_ALLOW_CONGESTION": 1,
    "IO_PIN_H_LENGTH": 2,
    "IO_PIN_V_LENGTH": 2,
    "RUN_CTS": 1,
    "MAGIC_DEF_LABELS": 0,
    "MAGIC_WRITE_LEF_PINONLY": 1,
}


# The settings the final layout (run o21) used beyond the table above; the runs
# behind them are in docs/microarch.md.
#   LAYERS_RC etc.       wire resistance and capacitance fitted to extraction
#   CELL_LIBS            library copies whose default fanout limit is 32, not 8
#   DECAP_CELLS          plain fillers: the decoupling cells block Metal1 routing
#   PL_SOFT_OBSTRUCTIONS thin placement-free columns where Metal3 was full
#   meta                 adds the clock-gate and buffer-chain repair steps
CONFIG.update({'PL_RESIZER_SETUP_SLACK_MARGIN': 1.0,
 'PL_RESIZER_HOLD_SLACK_MARGIN': 0.1,
 'GRT_RESIZER_SETUP_SLACK_MARGIN': 0.3,
 'GRT_RESIZER_HOLD_SLACK_MARGIN': 0.15,
 'RUN_POST_GRT_RESIZER_TIMING': True,
 'meta': {'flow': 'Classic',
          'substituting_steps': {'+OpenROAD.GeneratePDN': 'Project.ExtendPowerStripes',
                                 '+OpenROAD.ResizerTimingPostCTS': 'Project.DiodesOnSramPins',
                                 '+OpenROAD.CTS': 'Project.ReconnectClockGates',
                                 '-OpenROAD.GlobalRouting': 'Project.RemoveBufferChains'}},
 'LAYERS_RC': {'*': {'Metal1': {'res': 0.000847, 'cap': 0.000167},
                     'Metal2': {'res': 0.000518, 'cap': 0.000148},
                     'Metal3': {'res': 0.000517, 'cap': 0.000216},
                     'Metal4': {'res': 0.000513, 'cap': 0.000175}}},
 'SIGNAL_WIRE_RC_LAYERS': ['Metal2', 'Metal3'],
 'CLOCK_WIRE_RC_LAYERS': ['Metal2', 'Metal3'],
 'ERROR_ON_UNMAPPED_CELLS': False,
 'DECAP_CELLS': ['sg13cmos5l_fill_8', 'sg13cmos5l_fill_4'],
 'PL_TARGET_DENSITY_PCT': 57,
 'GRT_ADJUSTMENT': 0.1,
 'CTS_ROOT_BUFFER': 'sg13cmos5l_buf_8',
 'CTS_CLK_BUFFERS': ['sg13cmos5l_buf_4', 'sg13cmos5l_buf_2'],
 'CTS_SINK_CLUSTERING_SIZE': 16,
 'MAX_FANOUT_CONSTRAINT': 32,
 'CELL_LIBS': {'*_typ_1p20V_25C': ['dir::../macros/lib_fo/sg13cmos5l_stdcell_typ_1p20V_25C.lib'],
               '*_fast_1p32V_m40C': ['dir::../macros/lib_fo/sg13cmos5l_stdcell_fast_1p32V_m40C.lib'],
               '*_slow_1p08V_125C': ['dir::../macros/lib_fo/sg13cmos5l_stdcell_slow_1p08V_125C.lib']},
 'PL_SOFT_OBSTRUCTIONS': ['226 204 233 300',
                          '254 204 261 300',
                          '282 204 289 300',
                          '310 204 317 300',
                          '338 204 345 300',
                          '758 228 765 400',
                          '786 228 793 400',
                          '814 228 821 400',
                          '842 228 849 400'],
 'GRT_ANTENNA_REPAIR_MARGIN': 30})


def main():
    check()
    cfg = dict(CONFIG)
    cfg["MACROS"] = macros()
    cfg["ROUTING_OBSTRUCTIONS"] = obstructions()
    path = os.path.join(ROOT, "src", "config.json")
    with open(path, "w") as f:
        json.dump(cfg, f, indent=2)
        f.write("\n")
    print(f"wrote {path}: {len(PLACEMENT)} macros")


if __name__ == "__main__":
    main()
