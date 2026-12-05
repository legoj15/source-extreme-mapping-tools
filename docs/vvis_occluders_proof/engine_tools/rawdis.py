import sys,pefile,capstone
pe=pefile.PE(sys.argv[1],fast_load=True); img=pe.get_memory_mapped_image(); base=pe.OPTIONAL_HEADER.ImageBase
a=int(sys.argv[2],16)-base; n=int(sys.argv[3]) if len(sys.argv)>3 else 40
md=capstone.Cs(capstone.CS_ARCH_X86,capstone.CS_MODE_64)
for k,i in enumerate(md.disasm(img[a:a+400],base+a)):
    print('%x: %s %s'%(i.address,i.mnemonic,i.op_str))
    if i.mnemonic=='ret' or k>n: break
