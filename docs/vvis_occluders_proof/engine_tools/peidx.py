"""Index a PE x64 binary: functions from .pdata, RIP-relative refs and direct calls per function.
Usage:
  python -I peidx.py build BIN OUT.pkl
  python -I peidx.py str OUT.pkl 'substring'            -> strings containing substring with referencing funcs
  python -I peidx.py dis OUT.pkl 0xADDR [n]             -> disassemble function containing ADDR (annotated)
  python -I peidx.py callers OUT.pkl 0xADDR             -> functions calling the function at ADDR
  python -I peidx.py refs OUT.pkl 0xADDR                -> functions referencing data at ADDR
  python -I peidx.py f32 OUT.pkl 0xADDR                 -> read float/double at ADDR
"""
import sys, pickle, struct, re, bisect
import pefile, capstone
from capstone import x86

def load(binp):
    pe = pefile.PE(binp, fast_load=False)
    base = pe.OPTIONAL_HEADER.ImageBase
    img = pe.get_memory_mapped_image()
    return pe, base, img

def build(binp, outp):
    pe, base, img = load(binp)
    funcs = []
    for e in pe.DIRECTORY_ENTRY_EXCEPTION:
        s = e.struct
        funcs.append((s.BeginAddress, s.EndAddress, s.UnwindData))
    funcs.sort()
    # merge chained unwind fragments: keep as-is (fragments are separate ranges)
    md = capstone.Cs(capstone.CS_ARCH_X86, capstone.CS_MODE_64)
    md.detail = True
    refs = {}   # target rva -> set(func begin)
    calls = {}  # callee rva -> set(func begin)
    frefs = {}  # func begin -> list of (insn rva, target rva, kind)
    for (b, e, u) in funcs:
        code = img[b:e]
        lst = []
        for ins in md.disasm(code, base + b):
            rva = ins.address - base
            for op in ins.operands:
                if op.type == x86.X86_OP_MEM and op.mem.base == x86.X86_REG_RIP:
                    t = rva + ins.size + op.mem.disp
                    refs.setdefault(t, set()).add(b)
                    lst.append((rva, t, 'm'))
                elif op.type == x86.X86_OP_IMM and ins.mnemonic in ('call', 'jmp') :
                    t = op.imm - base
                    if ins.mnemonic == 'call':
                        calls.setdefault(t, set()).add(b)
                    lst.append((rva, t, ins.mnemonic))
        frefs[b] = lst
    # strings: ascii >= 4
    strs = {}
    for sec in pe.sections:
        name = sec.Name.rstrip(b'\0').decode()
        if name not in ('.rdata', '.data'):
            continue
        va = sec.VirtualAddress
        data = img[va:va + sec.Misc_VirtualSize]
        for m in re.finditer(rb'[\x20-\x7e\t\n\r]{4,}\x00', data):
            strs[va + m.start()] = m.group()[:-1].decode('latin1')
    pickle.dump(dict(bin=binp, base=base, funcs=funcs, refs=refs, calls=calls, frefs=frefs, strs=strs), open(outp, 'wb'))
    print('funcs', len(funcs), 'strings', len(strs))

def fstart(D, rva):
    fs = D['funcs']
    i = bisect.bisect_right([f[0] for f in fs], rva) - 1
    if i >= 0 and fs[i][0] <= rva < fs[i][1]:
        return fs[i]
    return None

def main():
    cmd = sys.argv[1]
    if cmd == 'build':
        build(sys.argv[2], sys.argv[3]); return
    D = pickle.load(open(sys.argv[2], 'rb'))
    base = D['base']
    if cmd == 'str':
        pat = sys.argv[3]
        for a, s in sorted(D['strs'].items()):
            if pat in s:
                fs = sorted(D['refs'].get(a, ()))
                print(hex(a + base), repr(s[:120]), [hex(f + base) for f in fs])
    elif cmd in ('callers', 'refs'):
        a = int(sys.argv[3], 16) - base
        tab = D['calls'] if cmd == 'callers' else D['refs']
        for f in sorted(tab.get(a, ())):
            print(hex(f + base))
    elif cmd == 'dis':
        a = int(sys.argv[3], 16) - base
        f = fstart(D, a)
        if f is None:
            print('no func'); return
        # extend across chained fragments: follow while next func begins at end and has chained unwind? just print this range
        b, e = f[0], f[1]
        if len(sys.argv) > 4:
            e = max(e, b + int(sys.argv[4], 0))
        pe, _, img = load(D['bin'])
        md = capstone.Cs(capstone.CS_ARCH_X86, capstone.CS_MODE_64)
        md.detail = True
        print('func', hex(b + base), '-', hex(f[1] + base))
        for ins in md.disasm(img[b:e], base + b):
            rva = ins.address - base
            note = ''
            for op in ins.operands:
                if op.type == x86.X86_OP_MEM and op.mem.base == x86.X86_REG_RIP:
                    t = rva + ins.size + op.mem.disp
                    note = ' ; [%s]' % hex(t + base)
                    if t in D['strs']:
                        note += ' "%s"' % D['strs'][t][:80]
                    else:
                        raw = img[t:t + 8]
                        if len(raw) == 8:
                            fl = struct.unpack('<f', raw[:4])[0]
                            dd = struct.unpack('<d', raw)[0]
                            note += ' f32=%g f64=%g u32=%#x' % (fl, dd, struct.unpack('<I', raw[:4])[0])
                elif op.type == x86.X86_OP_IMM and ins.mnemonic == 'call':
                    t = op.imm - base
                    note = ' ; call %s' % hex(op.imm)
            print('%x: %-8s %s%s' % (ins.address, ins.mnemonic, ins.op_str, note))
    elif cmd == 'f32':
        a = int(sys.argv[3], 16) - base
        pe, _, img = load(D['bin'])
        raw = img[a:a + 16]
        print(struct.unpack('<4f', raw), struct.unpack('<2d', raw))

main()
