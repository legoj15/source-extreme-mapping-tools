import sys,pickle,capstone,pefile,re
D=pickle.load(open(sys.argv[1],'rb')); base=D['base']; g=int(sys.argv[2],16)-base; offs=sys.argv[3:]
pe=pefile.PE(D['bin'],fast_load=True); img=pe.get_memory_mapped_image()
md=capstone.Cs(capstone.CS_ARCH_X86,capstone.CS_MODE_64); md.detail=True
from capstone import x86
for f in sorted(D['refs'].get(g,())):
    b,e=[x for x in D['funcs'] if x[0]==f][0][:2]
    ins=list(md.disasm(img[b:e],base+b))
    for k,i in enumerate(ins):
        if i.mnemonic=='call' and any(i.op_str.endswith('+ %s]'%o) for o in offs):
            # check a load of g in previous 12 instrs
            ok=False
            for j in ins[max(0,k-12):k]:
                for op in j.operands:
                    if op.type==x86.X86_OP_MEM and op.mem.base==x86.X86_REG_RIP and j.address-base+j.size+op.mem.disp==g: ok=True
            if ok: print(hex(f+base),hex(i.address),i.op_str)
