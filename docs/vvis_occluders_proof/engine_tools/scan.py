import sys,pickle,capstone,pefile,re
D=pickle.load(open(sys.argv[1],'rb')); base=D['base']
pe=pefile.PE(D['bin'],fast_load=True); img=pe.get_memory_mapped_image()
md=capstone.Cs(capstone.CS_ARCH_X86,capstone.CS_MODE_64)
pats=[re.compile(p) for p in sys.argv[2:]]
for (b,e,u) in D['funcs']:
    txt=[f"{i.mnemonic} {i.op_str}" for i in md.disasm(img[b:e],base+b)]
    if all(any(p.search(t) for t in txt) for p in pats):
        print(hex(b+base),hex(e+base))
