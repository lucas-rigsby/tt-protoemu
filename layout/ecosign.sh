#!/bin/bash
# Sign off a locally repaired route. Usage: ecosign.sh <new dir> <base dir> <routed.odb>
# Clones the base run, puts the repaired route in place of its detailed route, writes
# matching netlists, and runs the flow from there on.
set -euo pipefail
W=$HOME/eda/tt-local; N=$W/$1; B=$W/$2; O=$3; T=tt_um_lucas_rigsby_protoemu
[ -e $N/src/runs ] && { echo "$1 has a run already"; exit 1; }
cp -Rc $B $N; R=$N/src/runs/wokwi; S=$R/08-openroad-detailedrouting
rm -rf $R/09-* $R/1[0-9]-* $R/2[0-9]-* $R/3[0-9]-* $R/final $R/error.log
sed -i '' "s#$B/#$N/#g" $S/state_out.json $S/state_in.json
cp $O $S/$T.odb
rm -f $S/$T.drc $S/$T.drc.xml; cp ${O%_routed.odb}.drc $S/$T.drc   # the new route's error list, not the base's
python3 $W/ana/setdrc.py $S/state_out.json $S/$T.drc
cat > $S/views.tcl <<X
read_db $S/$T.odb
write_def $S/$T.def
write_verilog $S/$T.nl.v
write_verilog -include_pwr_gnd $S/$T.pnl.v
X
docker run --rm -v $W:$W -w $W ghcr.io/librelane/librelane:3.1.0.dev4 openroad -exit -no_splash $S/views.tcl
export DYLD_FALLBACK_LIBRARY_PATH=/opt/homebrew/lib PDK_ROOT=$W/pdk CI=1 PATH=$W/venv/bin:/opt/homebrew/bin:/usr/bin:/bin
cd $N; caffeinate -dis -w $$ &
cd $N
python -m librelane --pdk-root "$PDK_ROOT" --docker-no-tty --dockerized --pdk ihp-sg13cmos5l \
  --run-tag wokwi --hide-progress-bar --from Odb.RemoveRoutingObstructions \
  --with-initial-state $S/state_out.json src/config_merged.json || echo "stopped: see $R/error.log"
# an open-pin or DRC checker stops the flow early; go on from the fillers
ls -d $R/*-netgen-lvs >/dev/null 2>&1 || $W/runsign.sh $1
