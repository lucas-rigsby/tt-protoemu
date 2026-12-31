# o25 -> o26: a delay cell in front of the 4 hold-violating D pins and a diode at the antenna-violating pin. openroad -python
import odb
import os; W=os.path.expanduser('~/eda/tt-local/')
db=odb.dbDatabase.create(); odb.read_db(db,W+'ana/eco/o25_routed.odb'); b=db.getChip().getBlock(); u=b.getDbUnitsPerMicron(); tech=db.getTech()
DLY=[('_41677_',788.16,442.26,'R0'),('_42993_',11.52,139.86,'R0'),('_42590_',29.76,136.08,'MX'),('_43007_',2.88,177.66,'R0')]
gx=b.getGCellGrid().getGridX(); gy=b.getGCellGrid().getGridY()
def snap(v,g,up):
    c=[k for k in g if (k>=v if up else k<=v)]; return min(c) if up else max(c)
def place(name,master,x,y,o):
    i=odb.dbInst.create(b,db.findMaster(master),name); i.setOrient(o); i.setLocation(round(x*u),round(y*u)); i.setPlacementStatus('PLACED'); i.setSourceType('TIMING')
    q=i.getBBox()
    for j in b.getInsts():
        p=j.getBBox()
        if j.getName()!=name and p.xMin()<q.xMax() and p.xMax()>q.xMin() and p.yMin()<q.yMax() and p.yMax()>q.yMin(): raise SystemExit(f'{name} overlaps {j.getName()}')
    for t in i.getITerms():
        if t.getSigType() in('POWER','GROUND'):
            t.connect(next(z.getNet() for z in ref.getITerms() if z.getSigType()==t.getSigType()))
    return i
def guides(net):
    xs=[];ys=[]
    for t in net.getITerms(): 
        q=t.getBBox(); xs+= [q.xMin(),q.xMax()]; ys+=[q.yMin(),q.yMax()]
    r=odb.Rect(snap(min(xs),gx,0),snap(min(ys),gy,0),snap(max(xs),gx,1),snap(max(ys),gy,1))
    for l,v in(('Metal1','Metal2'),('Metal2','Metal3'),('Metal3','Metal3')): odb.dbGuide.create(net,tech.findLayer(l),tech.findLayer(v),r,False)
def unroute(net):
    if net.getWire(): odb.dbWire.destroy(net.getWire())
n0=b.findNet('net3371'); print('example guides',[(g.getLayer().getName(),g.getViaLayer().getName(),[c/u for c in(g.getBox().xMin(),g.getBox().yMin(),g.getBox().xMax(),g.getBox().yMax())]) for g in list(n0.getGuides())[:4]])
for k,(f,x,y,o) in enumerate(DLY):
    ref=b.findInst(f); d=ref.findITerm('D'); old=d.getNet(); assert old.getITermCount()==2
    i=place(f'eco_hold_{k}','sg13cmos5l_dlygate4sd1_1',x,y,o); new=odb.dbNet.create(b,f'eco_hold_net_{k}')
    d.disconnect(); d.connect(new); i.findITerm('X').connect(new); i.findITerm('A').connect(old)
    unroute(old); guides(old); guides(new); print(f,'delayed',old.getName())
ref=b.findInst('fanout3369'); i=place('eco_antenna_0','sg13cmos5l_antennanp',1128.48,434.7,'R0'); i.findITerm('A').connect(n0); unroute(n0); guides(n0)
print('nets without wire',sum(1 for n in b.getNets() if not n.getWire() and not n.isSpecial() and n.getITermCount()+n.getBTermCount()>1))
odb.write_db(db,W+'ana/eco2/o26_cut.odb')
