import sys,pickle
D=pickle.load(open(sys.argv[1],'rb')); base=D['base']; a=int(sys.argv[2],16)-base; n=int(sys.argv[3]) if len(sys.argv)>3 else 4
fs=D['funcs']
import bisect
i=bisect.bisect_right([f[0] for f in fs],a)-1
for f in fs[max(0,i-n):i+n+1]:
    print(hex(f[0]+base),hex(f[1]+base),'callers',len(D['calls'].get(f[0],())))
