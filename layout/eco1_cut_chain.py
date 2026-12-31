# Cut the leftover buffer chain out of o21's routed layout and unroute only the nets involved. openroad -python eco.py
import odb
from openroad import Tech, Design
import os; W=os.path.expanduser('~/eda/tt-local/')
db=odb.dbDatabase.create(); odb.read_db(db, W+'o21/src/runs/wokwi/08-openroad-detailedrouting/tt_um_lucas_rigsby_protoemu.odb')
blk=db.getChip().getBlock(); u=blk.getDbUnitsPerMicron()
chain=set(open(W+'ana/eco/chain.txt').read().split()); viol=open(W+'ana/eco/nets.txt').read().split()
inst={i.getName():i for i in blk.getInsts()}
heads=[n for n in chain if inst[n].findITerm('A').getNet().getFirstOutput().getInst().getName() not in chain]
assert len(heads)==1; keep=inst[heads[0]].findITerm('A').getNet()
dead=[inst[n].findITerm('X').getNet() for n in chain]; diodes=0; moved=0
for net in dead:
    for t in list(net.getITerms()):
        i=t.getInst()
        if i.getName() in chain: continue
        if 'antenna' in i.getMaster().getName(): odb.dbInst.destroy(i); diodes+=1
        else: t.disconnect(); t.connect(keep); moved+=1
names={n.getName() for n in dead}
for n in chain: odb.dbInst.destroy(inst[n])
g0=len(keep.getGuides())
for n in dead:
    for g in n.getGuides(): odb.dbGuide.create(keep,g.getLayer(),g.getViaLayer(),g.getBox(),False)
    odb.dbNet.destroy(n)
rip=0; missing=[]
for name in set(viol)|{keep.getName()}:
    if name in names: continue
    net=blk.findNet(name) or blk.findNet(name.replace('[','\\[').replace(']','\\]'))
    if net is None: missing.append(name); continue
    if net.getSigType() in('POWER','GROUND'): print('supply, left alone',name); continue
    w=net.getWire()
    if w: odb.dbWire.destroy(w); rip+=1
un=[n.getName() for n in blk.getNets() if not n.getWire() and not n.isSpecial() and n.getITermCount()+n.getBTermCount()>1]
print('removed',len(chain),'buffers',diodes,'diodes; moved',moved,'loads to',keep.getName(),'; unrouted',rip,'missing',missing[:5],'; nets without wire',len(un), '; guides on kept net',len(keep.getGuides()),'guides elsewhere',sum(len(n.getGuides())>0 for n in blk.getNets()))
odb.write_db(db,W+'ana/eco/o25_cut.odb')
