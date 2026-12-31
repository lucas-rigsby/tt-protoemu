# Pin-by-pin comparison of the extracted layout with the netlist: which nets are merged (shorts) or split (opens),
# and which of them the router reports. args: run dir
import re,sys,glob,collections as C
R=sys.argv[1]; cl=lambda s:s.replace('\\','')
sp=glob.glob(R+'/*magic-spiceextraction/*.spice')[0]; t=re.sub(r'\n\+',' ',open(sp).read())
ports={}; X={}; top=None
for l in t.split('\n'):
    w=l.split()
    if not w: continue
    if w[0].lower()=='.subckt': ports[w[1]]=w[2:]; top=w[1]
    elif l[0] in 'Xx' and top and top.startswith('tt_um'): X[cl(w[0][1:])]=(w[-1],w[1:-1])
norm=lambda s:re.sub(r'[/.\[\]]','_',cl(s))
L={norm(k):v for k,v in X.items()}
D=open(glob.glob(R+'/*fillinsertion/*.def')[0]).read(); N=D[D.index('\nNETS'):D.index('END NETS')]
l2s=C.defaultdict(set); s2l=C.defaultdict(C.Counter); seen=miss=0
for b in re.split(r'\n\s*- ',N)[1:]:
    n=cl(b.split()[0])
    for i,p in re.findall(r'\( (\S+) (\S+) \)',b.split('+')[0]):
        if i=='PIN': continue
        e=L.get(norm(i))
        if not e or p not in ports.get(e[0],[]): miss+=1; continue
        node=e[1][ports[e[0]].index(p)]; seen+=1; l2s[node].add(n); s2l[n][node]+=1
print('layout instances',len(X),'pins compared',seen,'not found',miss)
M=[v for v in l2s.values() if len(v)>1]; O={n:c for n,c in s2l.items() if len(c)>1}
pw=[n for k in('VGND','VPWR','VSS','VDD') for n in l2s.get(k,())]
print('merged groups',len(M),'nets in them',sum(map(len,M)),'split nets',len(O),'signal nets on power',pw)
drc=open(glob.glob(R+'/*detailedrouting/*.drc')[0]).read(); P=set()
for b in drc.split('violation type:')[1:]:
    if b.split()[0]=='Short': P.add(frozenset(cl(x) for x in re.findall(r'net:(\S+)',b.split('\n')[1])))
adj=C.defaultdict(set)
for p in P:
    for a in p: adj[a]|=p-{a}
def reach(a):
    s={a};q=[a]
    while q:
        for y in adj[q.pop()]:
            if y not in s: s.add(y); q.append(y)
    return s
ok=sum(1 for g in M if g<=reach(next(iter(g)))); print('merged groups explained by router shorts',ok,'of',len(M))
for g in M:
    if not g<=reach(next(iter(g))): print('  UNEXPLAINED',sorted(g))
same=sum(1 for p in P if len({min(s2l[n]) for n in p if n in s2l})==1 and len(p)>1); print('router pairs',len(P),'really merged in the layout',same)
for n,c in list(O.items())[:12]: print('  split',n,dict(c),'in short:',n in adj)
