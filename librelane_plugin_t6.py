"""
LibreLane plugin for the T6 skeleton: the steps beyond Tiny Tapeout's own SRAM
power step (Project.ExtendPowerStripes, in librelane_plugin_sram_pdn.py and
odb_stripes.py, copied unmodified from TinyTapeout/ttihp-cmos5l-sram-example
15ac9bc8). Taken from the PRISM reference design's librelane_plugin_prism_pdn.py
(github.com/kdp1965/ihp-um-janestreet-prism, Apache-2.0, Ken Pettit), unchanged.

LibreLane imports every module on the Python path whose name starts with
``librelane_plugin_``. ``python -m librelane`` puts the current directory on
that path, and the Tiny Tapeout GDS action runs it from the repository root
(inside the LibreLane container too, which mounts the working directory and
runs ``python3 -m librelane``), so this file is found without installing it.
src/config.json inserts the steps with ``meta.substituting_steps``:

    "+OpenROAD.ResizerTimingPostCTS": "Project.DiodesOnSramPins"
"""
import json as _json
import os
import re as _re
import types as _types
from typing import List

from librelane.config import Variable
from librelane.steps import Step
from librelane.steps.odb import OdbpyStep
from librelane.steps.openroad import DetailedPlacement
from librelane.steps.step import CompositeStep

SCRIPTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "scripts")


# --- antenna: one diode on every signal input pin of the IHP SRAMs (their LEF
# has no antenna data, so the rule-based repair cannot see those nets), then a
# detailed placement to legalize them. Inserted before the first global route.
@Step.factory.register()
class SramPinDiodePlacement(OdbpyStep):
    id = "Project.SramPinDiodePlacement"
    name = "Diodes on SRAM Input Pins"

    def get_script_path(self):
        return os.path.join(SCRIPTS, "odb_sram_diodes.py")

    def get_command(self) -> List[str]:
        cell, pin = self.config["DIODE_CELL"].split("/")
        return super().get_command() + ["--diode-cell", cell, "--diode-pin", pin, "--macro-prefix", "RM_IHPSG13"]


@Step.factory.register()
class DiodesOnSramPins(CompositeStep):
    id = "Project.DiodesOnSramPins"
    name = "Diodes on SRAM Pins"
    Steps = [SramPinDiodePlacement, DetailedPlacement]


# --- LVS: netgen writes the IHP SRAM's power pin names (VDD!, VSS!,
# VDDARRAY!) into its JSON with a stray backslash ("\VDD!"), which is not a
# valid JSON escape, and librelane.steps.netgen.LVS dies in json.loads before
# the LVS checker runs. Give that module a json whose loads() repairs them.
import librelane.steps.netgen as _netgen  # noqa: E402

_BAD_ESCAPE = _re.compile(r'\\(\\|[^"\\/bfnrtu])')


def _repair_escapes(s):
    return _BAD_ESCAPE.sub(lambda m: '\\\\' if m.group(1) == '\\' else '\\\\' + m.group(1), s)


def _loads_repairing_escapes(s, *args, **kwargs):
    try:
        return _json.loads(s, *args, **kwargs)
    except _json.JSONDecodeError:
        return _json.loads(_repair_escapes(s), *args, **kwargs)


_netgen.json = _types.SimpleNamespace(
    loads=_loads_repairing_escapes, load=_json.load, dumps=_json.dumps, dump=_json.dump,
    JSONDecodeError=_json.JSONDecodeError,
)
