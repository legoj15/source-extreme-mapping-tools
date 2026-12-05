"""Per portal: distance of its .prt vertices from the leaf wall (dplane on the tree path of an adjacent
single-leaf cluster) it lies on, i.e. the normal offset of the flow's window from the engine's portal."""
import sys
from collections import defaultdict
from pathlib import Path
import numpy as np
sys.path[:0] = [str(Path(sys.argv[1]) / ".agents" / "scripts")]
import vvis_occluder_check as ck
b = ck.Bsp(sys.argv[2]); portals = ck.read_prt(sys.argv[3])
leafplanes = {}
stack = [(b.models[0][9], [])]
while stack:
    node, path = stack.pop()
    pn, c0, c1 = b.nodes[node]; pl = b.planes[pn]
    n = np.array(pl[:3], dtype=np.float64); d = float(pl[3])
    for c, it in ((c0, (n, d)), (c1, (-n, -d))):
        if c >= 0: stack.append((c, path + [it]))
        else: leafplanes[-1 - c] = path + [it]
cl = defaultdict(list)
for li, lf in enumerate(b.leafs):
    if lf[1] >= 0: cl[lf[1]].append(li)
offs = {True: [], False: []}
for c0, c1, pts in portals:
    for c in (c0, c1):
        ls = cl.get(c, [])
        if len(ls) != 1: continue
        best = None
        for n, d in leafplanes.get(ls[0], []):
            m = np.abs(pts @ n - d).max()
            if best is None or m < best[0]: best = (m, n)
        if best:
            ax = np.count_nonzero(np.abs(best[1]) == 1.0) == 1
            offs[ax].append(best[0])
        break
for ax in (True, False):
    v = np.array(offs[ax]) if offs[ax] else np.zeros(1)
    print(f"{'axial' if ax else 'non-axial'} portals: {len(offs[ax])}; normal offset of .prt vertices from the wall dplane: "
          f"max {v.max():.3e}, 99th pct {np.percentile(v, 99):.3e}, median {np.median(v):.3e}, >1e-4: {(v > 1e-4).sum()}, >1e-3: {(v > 1e-3).sum()}")
