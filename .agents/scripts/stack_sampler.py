"""Where a long-running native tool spends its time: periodic stack samples of every thread.

  sample  --pid N --out samples.txt [--every 20] [--sym DIR]
      Until the process ends, every --every seconds: attach cdb non-invasively, write every thread's
      stack with a time stamp, detach. The process is frozen only while the stacks are read (the
      'frozen' line per sample says how long cdb ran, an upper bound).
  report  samples.txt [--top 25]
      Busy threads per sample (a thread in a wait counts as idle), then the share of busy thread
      samples by innermost function of the tool (library and allocator frames are charged to their
      caller), by the call path from there outwards, and what the main thread was in. --from / --to (seconds) limit it to part of the run.

Needs cdb.exe (Windows Kits debuggers) and the tool's PDB beside it (or --sym). No symbol server is used.
"""
import argparse
import collections
import ctypes
import os
import re
import subprocess
import sys
import time

CDB = r"C:\Program Files (x86)\Windows Kits\10\Debuggers\x64\cdb.exe"
# library frames: charged to the tool function that called them, and counted apart as allocation
LIB = re.compile(r"^(std::|operator |BwHeap|mem(cpy|set|move)|_|malloc|free)|::\{[cd]tor\}|::operator")
HEAP = re.compile(r"BwHeap|operator (new|delete)|!Rtl\w*Heap", re.I)
WAITS = re.compile(r"!(Nt|Zw)(Wait|Delay|Yield|Remove|Read|Write|DeviceIo)|NtUserMsgWait|SleepConditionVariable", re.I)


def alive(pid):
    k = ctypes.WinDLL("kernel32", use_last_error=True)
    k.OpenProcess.restype = ctypes.c_void_p
    h = k.OpenProcess(0x00100000, False, pid)     # SYNCHRONIZE
    if not h:
        return False
    k.WaitForSingleObject.argtypes = [ctypes.c_void_p, ctypes.c_uint]
    k.CloseHandle.argtypes = [ctypes.c_void_p]
    r = k.WaitForSingleObject(h, 0)
    k.CloseHandle(h)
    return r == 0x102                              # WAIT_TIMEOUT: still running


def sample(a):
    env = dict(os.environ)
    env.pop("_NT_SYMBOL_PATH", None)
    env.pop("_NT_ALT_SYMBOL_PATH", None)
    t0, failed = time.time(), 0
    with open(a.out, "w", encoding="utf-8") as f:
        while alive(a.pid):
            t = time.time()
            try:
                p = subprocess.run([CDB, "-pv", "-p", str(a.pid), "-y", a.sym, "-c", "~*kc 40; qd"], env=env,
                                   stdin=subprocess.DEVNULL, capture_output=True, text=True, errors="replace", timeout=60)
                text = p.stdout
            except subprocess.TimeoutExpired:
                text = ""
            ok = "Call Site" in text
            failed += not ok
            f.write(f"@@ sample t={t - t0:.1f} frozen={time.time() - t:.2f} ok={int(ok)}\n{text if ok else ''}\n")
            f.flush()
            while time.time() < t + a.every and alive(a.pid):
                time.sleep(0.5)
    print(f"process ended after {time.time() - t0:.0f} s of sampling, {failed} failed samples")
    return 0


def parse(path):
    """[(t, frozen, [stack, ...])], a stack innermost first."""
    out, stacks, cur = [], None, None
    for line in open(path, encoding="utf-8", errors="replace"):
        line = line.rstrip()
        m = re.match(r"@@ sample t=([\d.]+) frozen=([\d.]+) ok=(\d)", line)
        if m:
            stacks = []
            if m.group(3) == "1":
                out.append((float(m.group(1)), float(m.group(2)), stacks))
            cur = None
        elif "Call Site" in line and stacks is not None:
            cur = []
            stacks.append(cur)
        elif cur is not None:
            s = re.sub(r"^[0-9a-f]{2,3} ", "", line.strip()).replace("(Inline Function) ", "")
            if re.search(r"[\w]+!", s) or s.startswith("0x"):
                cur.append(re.sub(r"\+0x[0-9a-f]+$", "", s))
            elif not s:
                cur = None
    return out


def report(a):
    data = [d for d in parse(a.samples) if a.start <= d[0] <= a.end]
    if not data:
        print("no usable samples")
        return 1
    tool = a.module + "!"
    leaf, step, main = collections.Counter(), collections.Counter(), collections.Counter()
    busy = heap = 0
    for _, _, stacks in data:
        for i, st in enumerate(stacks):
            own = [s[len(tool):] for s in st if s.startswith(tool)]
            if i == 0:
                main[own[0] if own else (st[0] if st else "?")] += 1
            if not own or not st or any(WAITS.search(s) for s in st[:3]):
                continue
            busy += 1
            heap += any(HEAP.search(s) for s in st)
            named = [s for s in own if not LIB.search(s)] or own
            leaf[named[0]] += 1
            step[" < ".join(named[:a.depth])] += 1
    print(f"{len(data)} samples over {data[-1][0] - data[0][0]:.0f} s, {busy} busy thread samples "
          f"({busy / len(data):.1f} threads busy on average), cdb {sum(d[1] for d in data) / len(data):.2f} s a sample; "
          f"{100 * heap / max(1, busy):.0f} % of the busy samples were allocating or freeing memory")
    for title, c, n in (("innermost function", leaf, busy), ("call path", step, busy), ("main thread in", main, len(data))):
        print(f"\n{title}:")
        for k, v in c.most_common(a.top):
            print(f"  {100 * v / max(1, n):5.1f} %  {k}")
    return 0


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
sub = ap.add_subparsers(dest="cmd", required=True)
s = sub.add_parser("sample")
s.add_argument("--pid", type=int, required=True)
s.add_argument("--out", required=True)
s.add_argument("--every", type=float, default=20)
s.add_argument("--sym", default=".")
r = sub.add_parser("report")
r.add_argument("samples")
r.add_argument("--module", default="bspwalk")
r.add_argument("--from", dest="start", type=float, default=0)
r.add_argument("--to", dest="end", type=float, default=1e18)
r.add_argument("--top", type=int, default=25)
r.add_argument("--depth", type=int, default=5)
a = ap.parse_args()
sys.exit(sample(a) if a.cmd == "sample" else report(a))
