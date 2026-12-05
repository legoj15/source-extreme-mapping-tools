import sys,pickle,capstone,pefile
from capstone import x86
D=pickle.load(open(sys.argv[1],'rb')); base=D['base']; t=int(sys.argv[2],16)-base
pe=pefile.PE(D['bin']); img=pe.get_memory_mapped_image()
md=capstone.Cs(capstone.CS_ARCH_X86,capstone.CS_MODE_64); md.detail=True
for f in sorted(D['refs'].get(t,())):
    b,e=[x for x in D['funcs'] if x[0]==f][0][:2]
    for ins in md.disasm(img[b:e],base+b):
        for i,op in enumerate(ins.operands):
            if op.type==x86.X86_OP_MEM and op.mem.base==x86.X86_REG_RIP and ins.address-base+ins.size+op.mem.disp==t:
                print(hex(f+base), hex(ins.address), ins.mnemonic, ins.op_str, 'W' if i==0 and ins.mnemonic.startswith('mov') else '')
