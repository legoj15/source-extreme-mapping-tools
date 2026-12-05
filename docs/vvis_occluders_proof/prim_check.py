# Read-only: how many occluder-candidate world faces are drawn by a primitive (not the fan),
# and whether each primitive is an oriented triangulation of the face cycle.
import sys, struct
sys.path[:0] = [sys.argv[1]]
import numpy as np
import vvis_occluder_check as vc
from collections import Counter
bsp = vc.Bsp(sys.argv[2])
d = bsp.data
def lump(i):
    o, l, v, _ = struct.unpack_from("<iiii", d, 8 + 16 * i); return o, l
po, pl = lump(37); prims = [struct.unpack_from("<BxHHHH", d, o) for o in range(po, po + pl // 10 * 10, 10)]
io, il = lump(39); pidx = struct.unpack_from(f"<{il//2}H", d, io)
wf0 = bsp.models[0][10]; wf1 = wf0 + bsp.models[0][11]
inleaf = set()
for (contents, cluster, mins, maxs, flb, nlb, flf, nlf) in bsp.leafs:
    if cluster < 0 or contents & vc.CONTENTS_SOLID: continue
    for k in range(nlf): inleaf.add(bsp.leaffaces[flf + k])
stats = Counter()
for fi in range(wf0, wf1):
    f = bsp.faces[fi]
    if fi not in inleaf or f[6] != -1 or f[4] < 3: continue
    stats['faces'] += 1
    nprim, first = struct.unpack_from("<HH", d, (lump(7)[0]) + 56 * fi + 48)
    nprim &= 0x7FFF
    if not nprim: continue
    stats['with_prim'] += 1
    pts = bsp.face_points(fi); n = bsp.face_normal(fi)
    for p in range(first, first + nprim):
        typ, fidx, cnt, fv, vc_ = prims[p]
        if typ != 0 or vc_ != 0: stats['prim_other_type_or_verts'] += 1; continue
        tris = [pidx[fidx + 3*t: fidx + 3*t + 3] for t in range(cnt // 3)]
        bad_idx = any(max(t) >= len(pts) for t in tris)
        if bad_idx: stats['prim_index_out_of_face'] += 1; continue
        s = [float(np.cross(pts[b]-pts[a], pts[c]-pts[a]) @ n) for a, b, c in tris]
        pos = sum(x > 1e-9 for x in s); neg = sum(x < -1e-9 for x in s); zero = len(s) - pos - neg
        stats['tri_cw'] += neg; stats['tri_ccw'] += pos; stats['tri_zero'] += zero
        if pos: stats['prim_with_ccw_tri'] += 1
        # chain boundary vs face cycle (by vertex index)
        bd = Counter()
        for a, b, c in tris:
            for u, v in ((a, b), (b, c), (c, a)):
                if bd[(v, u)]: bd[(v, u)] -= 1
                else: bd[(u, v)] += 1
        bd = +bd
        m = len(pts)
        cyc = Counter({(k, (k + 1) % m): 1 for k in range(m)})
        stats['prim_boundary_is_cycle' if bd == cyc else 'prim_boundary_differs'] += 1
print(sys.argv[2]); print(dict(stats))
