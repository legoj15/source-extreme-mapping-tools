import sys,pickle,capstone,pefile
D=pickle.load(open(sys.argv[1],'rb')); base=D['base']; t=int(sys.argv[2],16)
pe=pefile.PE(D['bin'],fast_load=True); img=pe.get_memory_mapped_image()
md=capstone.Cs(capstone.CS_ARCH_X86,capstone.CS_MODE_64)
for f in sorted(D['calls'].get(t-base,())):
    b,e=[x for x in D['funcs'] if x[0]==f][0][:2]
    ins=list(md.disasm(img[b:e],base+b))
    for k,i in enumerate(ins):
        if i.mnemonic=='call' and i.op_str==hex(t):
            ctx=[f"{j.mnemonic} {j.op_str}" for j in ins[max(0,k-6):k] if 'r9' in j.op_str]
            print(hex(f+base),hex(i.address),ctx)
