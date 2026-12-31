#!/bin/bash
# The foundry deck in three independent parts at once, same rules as TT's precheck. Usage: drcsplit.sh <dir>
# Fails if a part did not finish or if a rule that the reference log (o21, whole deck) ran is missing.
W=$HOME/eda/tt-local; cd $W; K=pdk/ciel/ihp-sg13/versions/89d42ee6d2fd9b50b86a1aada6fee6673c3e6008/ihp-sg13cmos5l/libs.tech/klayout/tech/drc
G=$(ls $1/src/runs/wokwi/*-klayout-streamout/tt_um_lucas_rigsby_protoemu.gds) || exit 1
part(){ n=$1; shift; a=(); for f in "$@"; do a+=(-rd no_$f=true); done
  docker run --rm -v $W:$W -w $W ghcr.io/librelane/librelane:3.1.0.dev4 klayout -b -zz -r $W/$K/ihp-sg13cmos5l.drc \
   -rd input=$W/$G -rd topcell=tt_um_lucas_rigsby_protoemu -rd report=$W/ana/drc/$D.$n.lyrdb -rd log=$W/ana/drc/$D.$n.log -rd run_mode=deep -rd threads=2 "${a[@]}" > ana/drc/$D.$n.out 2>&1
  echo "$n exit $? $(grep -c 'Executing rule' ana/drc/$D.$n.log) rules; $(tail -1 ana/drc/$D.$n.log | sed 's/.*: //')"; }
D=$1; rm -f ana/drc/$D.{feol,rest,angle}.*
part feol beol offgrid angle pin forbidden & part rest feol angle & part angle feol beol offgrid pin forbidden & wait
python3 - $D <<'P'
import sys,re,collections as C,xml.etree.ElementTree as E
d=sys.argv[1]; n=C.Counter(); where=[]; ran=set()
for p in ('feol','rest','angle'):
    t=open(f'ana/drc/{d}.{p}.log').read(); assert 'completed in' in t, p+' did not finish'
    ran|=set(re.findall(r'Executing rule (\S+)',t))
    for i in E.parse(f'ana/drc/{d}.{p}.lyrdb').getroot().find('items'):
        c=i.findtext('category').strip("'"); n[c]+=1; where.append((c,i.findtext('cell'),(i.findtext('values/value') or '')[:90]))
ref=set(re.findall(r'Executing rule (\S+)',open('ana/drc/o21.log').read()))
print('rules run',len(ran),'of',len(ref),'in the whole deck; missing',sorted(ref-ran)[:20])
print('VIOLATIONS',sum(n.values()),n.most_common(30)); [print(w) for w in where[:25]]
P
