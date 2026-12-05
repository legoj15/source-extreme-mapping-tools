# list direct-call closure from a function, flag those containing given patterns
import sys,pickle,capstone,pefile,re,bisect
D=pickle.load(open(sys.argv[1],'rb')); base=D['base']
pe=pefile.PE(D['bin'],fast_load=True); img=pe.get_memory_mapped_image()
md=capstone.Cs(capstone.CS_ARCH_X86,capstone.CS_MODE_64)
starts=[f[0] for f in D['funcs']]
def fr(a):
    i=bisect.bisect_right(starts,a)-1; return D['funcs'][i]
root=int(sys.argv[2],16)-base; depth=int(sys.argv[3]); pats=[re.compile(p) for p in sys.argv[4:]]
seen=set(); q=[(root,0)]
def body(b):
    # function plus following chained fragments (no callers) until next called func
    i=starts.index(b); out=[]; e=D['funcs'][i][1]; out.append((b,e)); j=i+1
    while j<len(starts) and starts[j]<=e+16 and len(D['calls'].get(starts[j],()))==0:
        out.append(D['funcs'][j][:2]); e=D['funcs'][j][1]; j+=1
    return out
while q:
    a,d=q.pop(0)
    if a in seen or a not in starts: continue
    seen.add(a)
    for (b,e) in body(a):
        for ins in md.disasm(img[b:e],base+b):
            t=f"{ins.mnemonic} {ins.op_str}"
            for p in pats:
                if p.search(t): print('depth',d,'func',hex(a+base),hex(ins.address),t)
            if ins.mnemonic in('call','jmp') and ins.op_str.startswith('0x') and d<depth:
                q.append((int(ins.op_str,16)-base,d+1))
print('visited',len(seen))
