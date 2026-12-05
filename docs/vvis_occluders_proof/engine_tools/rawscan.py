import sys,pefile,struct,re
pe=pefile.PE(sys.argv[1],fast_load=True); img=pe.get_memory_mapped_image(); base=pe.OPTIONAL_HEADER.ImageBase
want=bytes.fromhex(sys.argv[2])
for sec in pe.sections:
    if sec.Name.rstrip(b'\0')!=b'.text': continue
    va=sec.VirtualAddress; data=img[va:va+sec.Misc_VirtualSize]
    # movss xmm0,[rip+d] ; ret
    for m in re.finditer(rb'\xf3\x0f\x10\x05(....)\xc3',data,re.S):
        d=struct.unpack('<i',m.group(1))[0]; t=va+m.start()+8+d
        if img[t:t+4]==want: print('movss-ret',hex(base+va+m.start()))
    # mov dword ptr [reg+disp8], imm32
    for m in re.finditer(rb'\xc7[\x40-\x47](.)'+re.escape(want),data,re.S):
        print('store disp8 %#x'%m.group(1)[0],hex(base+va+m.start()))
    for m in re.finditer(rb'\xc7[\x80-\x87](....)'+re.escape(want),data,re.S):
        print('store disp32 %#x'%struct.unpack('<i',m.group(1))[0],hex(base+va+m.start()))
