# put a repaired route's own error count into a flow state. args: state_out.json, .drc file
import sys,json
f,d=sys.argv[1:]; s=json.load(open(f)); m=s['metrics']; n=open(d).read().count('violation type:')
for k in [k for k in m if k.startswith('route__drc_errors__iter')]: del m[k]
m['route__drc_errors']=n; json.dump(s,open(f,'w'),indent=2); print('routing errors of this route:',n)
