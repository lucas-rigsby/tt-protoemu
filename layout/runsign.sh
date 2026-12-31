#!/bin/bash
# Signoff of a routed layout from filler cells on, past an open-pin error. Usage: runsign.sh <dir>
set -euo pipefail
W=$HOME/eda/tt-local; V=$W/$1
export DYLD_FALLBACK_LIBRARY_PATH=/opt/homebrew/lib PDK_ROOT=$W/pdk CI=1 PATH=$W/venv/bin:/opt/homebrew/bin:/usr/bin:/bin
cd $V; caffeinate -dis -w $$ &
python -m librelane --pdk-root "$PDK_ROOT" --docker-no-tty --dockerized --pdk ihp-sg13cmos5l \
  --run-tag wokwi --hide-progress-bar --from OpenROAD.FillInsertion \
  --with-initial-state $(ls -d src/runs/wokwi/*-odb-reportdisconnectedpins)/state_out.json src/config_merged.json
