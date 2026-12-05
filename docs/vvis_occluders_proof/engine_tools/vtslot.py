import pefile,struct,sys
pe=pefile.PE(sys.argv[1],fast_load=True); img=pe.get_memory_mapped_image(); base=pe.OPTIONAL_HEADER.ImageBase
slot=int(sys.argv[2],16)-base
text=[s for s in pe.sections if s.Name.rstrip(b'\0')==b'.text'][0]
def is_code(p): return text.VirtualAddress<=p-base<text.VirtualAddress+text.Misc_VirtualSize
a=slot
while True:
    q=struct.unpack('<Q',img[a-8:a])[0]
    if not is_code(q): break
    a-=8
col=struct.unpack('<Q',img[a-8:a])[0]-base
sig,off,cdoff,td=struct.unpack('<IIII',img[col:col+16])
name=img[td+0x10:td+0x60].split(b'\0')[0]
print('vtable',hex(a+base),'index',(slot-a)//8,'COL sig',sig,'offset',off,'class',name)
