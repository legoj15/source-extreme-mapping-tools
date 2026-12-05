# Read-only: world faces (listed in a non-solid clustered leaf, not displacements,
# wound clockwise per vvis's fan rule) whose vertices ALL lie behind their own
# planenum plane. The engine culls a leaf (func_detail) face on the CPU by that
# plane: R_DrawLeaf skips it when dot(n, eye) - dist < BACKFACE_EPSILON (-0.01)
# (engine/gl_rsurf.cpp:57, :2496). vvis's slab for such a face is [dlo, dhi] with
# dhi < 0, and the side test only asks S to clear dhi + 0.05. A camera between
# dhi + 0.05 and -0.01 sees the face's front by winding but the engine never draws it.
import sys, struct
sys.path[:0] = [sys.argv[1]]
import numpy as np
import vvis_occluder_check as vc
from collections import Counter

for path in sys.argv[2:]:
    bsp = vc.Bsp(path)
    wf0 = bsp.models[0][10]; wf1 = wf0 + bsp.models[0][11]
    inleaf = set()
    for (contents, cluster, mins, maxs, flb, nlb, flf, nlf) in bsp.leafs:
        if cluster < 0 or contents & vc.CONTENTS_SOLID:
            continue
        for k in range(nlf):
            inleaf.add(bsp.leaffaces[flf + k])
    st = Counter(); worst = []
    d = bsp.data
    fo = struct.unpack_from("<i", d, 8 + 16 * 7)[0]
    po = struct.unpack_from("<i", d, 8 + 16 * 1)[0]
    for fi in range(wf0, wf1):
        f = bsp.faces[fi]
        if fi not in inleaf or f[6] != -1 or f[4] < 3:
            continue
        planenum, side, onnode = struct.unpack_from("<HBB", d, fo + 56 * fi)
        nx, ny, nz, dist = struct.unpack_from("<4f", d, po + 20 * planenum)
        n = np.array([nx, ny, nz], dtype=np.float64)
        pts = np.array(bsp.face_points(fi), dtype=np.float64)
        dd = pts @ n - float(dist)
        # vvis's fan rule: every fan triangle clockwise from the front, none ccw
        s = [float(np.cross(pts[k] - pts[0], pts[k + 1] - pts[0]) @ n) for k in range(1, len(pts) - 1)]
        if not (all(x <= 0 for x in s) and any(x < 0 for x in s)) or np.abs(dd).max() > 0.5:
            continue
        st["usable_geom"] += 1
        dhi = dd.max()
        if dhi < -0.011:
            st["all_behind_by_0.06"] += 1
            st["onnode" if onnode else "leafface"] += 1
            worst.append((dhi, fi))
        elif dhi < 0:
            st["all_behind_less"] += 1
    worst.sort()
    print(path, dict(st))
    print("   most behind (dhi, face):", [(round(a, 3), b) for a, b in worst[:6]])
