import sys,pickle,struct,pefile
D=pickle.load(open(sys.argv[1],'rb')); pe=pefile.PE(D['bin']); img=pe.get_memory_mapped_image(); base=D['base']
pat=bytes.fromhex(sys.argv[2])
for sec in pe.sections:
    n=sec.Name.rstrip(b'\0').decode()
    if n not in ('.rdata','.data'): continue
    va=sec.VirtualAddress; data=img[va:va+sec.Misc_VirtualSize]
    i=data.find(pat)
    while i>=0:
        a=va+i
        fs=sorted(D['refs'].get(a,()))
        if fs: print(n,hex(a+base),[hex(f+base) for f in fs])
        i=data.find(pat,i+1)
