#!/bin/bash
# Tiny Tapeout precheck on a finished layout. Usage: precheck.sh <dir> [nodrc]   (nodrc: skip the foundry deck)
set -euo pipefail
W=$HOME/eda/tt-local; V=$W/$1; T=tt_um_lucas_rigsby_protoemu; F=$V/src/runs/wokwi/final; D=$W/ana/pre/$1
mkdir -p $D/tt_submission; cp $V/info.yaml $D/
cp $F/gds/$T.gds $F/lef/$T.lef $D/tt_submission/; cp $F/nl/$T.nl.v $D/tt_submission/$T.v
export PDK_ROOT=$W/pdk PDK=ihp-sg13cmos5l PATH=$W/ana/pre/bin:$W/venv/bin:/opt/homebrew/bin:/usr/bin:/bin
cd $V/tt/precheck
python - "$D/tt_submission/$T.gds" "${2:-}" <<'P'
import sys
sys.path.insert(0,'.')
import precheck
if sys.argv[2]=='nodrc': precheck.klayout_sg13cmos5l=lambda *a: print('foundry deck skipped here (runkdrc.sh)')
sys.argv=['precheck.py','--gds',sys.argv[1],'--tech','ihp-sg13cmos5l']
precheck.main()
P
