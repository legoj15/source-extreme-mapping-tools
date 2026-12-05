import sys,pickle,capstone,pefile,re
D=pickle.load(open(sys.argv[1],'rb')); base=D['base']
lo=int(sys.argv[2],16)-base; hi=int(sys.argv[3],16)-base
pe=pefile.PE(D['bin'],fast_load=True); img=pe.get_memory_mapped_image()
md=capstone.Cs(capstone.CS_ARCH_X86,capstone.CS_MODE_64)
pats=[re.compile(p) for p in sys.argv[4:]]
for (b,e,u) in D['funcs']:
    if not(lo<=b<hi): continue
    txt=[f"{i.mnemonic} {i.op_str}" for i in md.disasm(img[b:e],base+b)]
    if all(any(p.search(t) for t in txt) for p in pats):
        print(hex(b+base),hex(e+base),len(txt),'callers',len(D['calls'].get(b,())))
