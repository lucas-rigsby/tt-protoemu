# cells whose input pins are missing in a layout netlist. args: *.nl.v files
import re,sys,glob
ins={}
for f in glob.glob('pdk/ciel/ihp-sg13/versions/*/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/lef/*.lef'):
    for m,b in re.findall(r"MACRO (\S+)(.*?)END \1",open(f,errors='ignore').read(),re.S):
        ins[m]={p for p,q in re.findall(r"PIN (\S+)(.*?)END \1",b,re.S) if re.search(r"DIRECTION\s+INPUT",q) and not re.search(r"USE\s+(POWER|GROUND)",q)}
for p in sys.argv[1:]:
    t=open(p).read(); n=0; bad=[]
    for c,i,b in re.findall(r'^\s*(sg13cmos5l_\w+)\s+(\\\S+ |\S+)\s*\((.*?)\);',t,re.S|re.M):
        n+=1; pins=set(re.findall(r'\.(\w+)\s*\(\s*[^)\s]',b)); miss=ins.get(c,set())-pins
        if miss: bad.append((c[11:],i.strip(),sorted(miss)))
    print(p.split('/')[0],p.split('/')[-2],'cells',n,'open:',len(bad),bad[:6])
