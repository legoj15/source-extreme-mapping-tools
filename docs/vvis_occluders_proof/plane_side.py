"""Refutation probe (scratch): opaque usable planar faces whose vertices all lie BEHIND their own dplane.
The engine culls a non-NOCULL world face when the camera is behind its dplane by more than |BACKFACE_EPSILON|
(0.01), whole face, before rasterising. occluders.cpp only requires S/W to clear the vertex slab by EPS_SIDE.
Per planenum group (upper bound of a component), report dhi = max vertex dist from the dplane; a camera at
dist in (dhi + 0.05, -0.01) is in front of the slab (vvis: 'blocked') yet behind the dplane (engine: culled)."""
import sys
from collections import defaultdict
from pathlib import Path
import numpy as np
sys.path[:0] = [str(Path(sys.argv[1]) / ".agents" / "scripts")]
import vvis_occluder_check as ck
b = ck.Bsp(sys.argv[2])
mats = ck.Materials(b.pak, sys.argv[3])
in_leaf = set()
for lf in b.leafs:
    if lf[1] >= 0 and not lf[0] & ck.CONTENTS_SOLID:
        in_leaf.update(b.leaffaces[lf[6]:lf[6] + lf[7]])
m0 = b.models[0]
per_face = []
grp = defaultdict(list)
for fi in range(m0[10], min(m0[10] + m0[11], len(b.faces))):
    f = b.faces[fi]
    if f[4] < 3 or f[6] >= 0 or fi not in in_leaf:
        continue
    name, flags = b.face_material(fi)
    kind, why = mats.classify(name, flags)
    if kind != 1:
        continue
    pts = b.face_points(fi).astype(np.float64)
    pl = b.planes[f[0]]
    n = np.array(pl[:3], dtype=np.float64); d = float(pl[3])
    dist = pts @ n - d
    if np.abs(dist).max() > 0.5 or not ck.fan_clockwise(pts, n):
        continue
    per_face.append((fi, dist.min(), dist.max(), name))
    grp[f[0]].append((dist.min(), dist.max()))
print(f"usable one-sided planar faces: {len(per_face)}")
for thr in (-0.004, -0.02, -0.04, -0.06, -0.1):
    nf = sum(1 for _, lo, hi, _n in per_face if hi < thr)
    print(f"  faces with every vertex behind its dplane by more than {-thr}: {nf}")
for thr in (0.004, 0.02, 0.04, 0.06, 0.1):
    nf = sum(1 for _, lo, hi, _n in per_face if lo > thr)
    print(f"  faces with every vertex in FRONT of its dplane by more than {thr}: {nf}")
worst = sorted(per_face, key=lambda t: t[2])[:8]
for fi, lo, hi, name in worst:
    print(f"   face {fi} {name}: dist range [{lo:.4f}, {hi:.4f}]")
gw = sum(1 for k, v in grp.items() if max(h for _, h in v) < -0.06)
print(f"planenum groups (superset of a component) entirely behind the dplane by > 0.06: {gw} of {len(grp)}")
