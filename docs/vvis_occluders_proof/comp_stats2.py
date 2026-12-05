"""Read-only geometry numbers for the #192 proof design (scratch, not for the repo).

  python -I comp_stats.py <repo> <map.bsp> <map.prt> <game dir>

1. planar occluder components (opaque, drawn, flat <= 0.5, fan clockwise; joined along exactly shared
   edges per planenum, as occluders.cpp builds them): size distribution, share of faces and area in
   multi-face components.
2. eps_prt: for single-leaf clusters, how far the cluster's portal vertices (.prt text) lie outside the
   leaf's bounding planes (dplanes on the tree path), split axial / non-axial plane.
3. outline edges that lie on a wall of a single-leaf cluster's leaf (what CoverOneWay skips): how many,
   how many of them lie on a plane that carries a portal of that leaf and come within 0.01 of the portal.
"""
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

repo = Path(sys.argv[1])
sys.path[:0] = [str(repo / ".agents" / "scripts")]
import vvis_occluder_check as ck  # noqa: E402

b = ck.Bsp(sys.argv[2])
portals = ck.read_prt(sys.argv[3])
mats = ck.Materials(b.pak, sys.argv[4])

# leaf planes from the tree (inside: n.x >= d)
leafplanes = {}
stack = [(b.models[0][9], [])]
while stack:
    node, path = stack.pop()
    pn, c0, c1 = b.nodes[node]
    pl = b.planes[pn]
    n = np.array(pl[:3], dtype=np.float64)
    d = float(pl[3])
    for c, item in ((c0, (n, d, pn)), (c1, (-n, -d, pn ^ 1))):
        p2 = path + [item]
        if c >= 0:
            stack.append((c, p2))
        else:
            leafplanes[-1 - c] = p2

cl_leaves = defaultdict(list)
for li, lf in enumerate(b.leafs):
    if lf[1] >= 0:
        cl_leaves[lf[1]].append(li)
cl_portals = defaultdict(list)
for c0, c1, pts in portals:
    cl_portals[c0].append(pts)
    cl_portals[c1].append(pts)

# --- 2. eps_prt
viol_ax, viol_nax = [], []
for c, ls in cl_leaves.items():
    if len(ls) != 1 or b.leafs[ls[0]][0] & ck.CONTENTS_SOLID:
        continue
    planes = leafplanes.get(ls[0], [])
    for pts in cl_portals.get(c, []):
        for p in pts:
            for n, d, _ in planes:
                v = d - float(n @ p)  # > 0: outside
                ax = np.count_nonzero(np.abs(n) == 1.0) == 1
                if v > -1e-3:  # only near-wall vertices matter
                    (viol_ax if ax else viol_nax).append(v)
for name, v in (("axial", viol_ax), ("non-axial", viol_nax)):
    v = np.array(v) if v else np.zeros(1)
    print(f"eps_prt {name}: {len(v)} portal-vertex/leaf-plane pairs within 1e-3 of the wall; "
          f"outside by max {v.max():.3e}, >1e-9: {(v > 1e-9).sum()}, >1e-6: {(v > 1e-6).sum()}, "
          f">1e-4: {(v > 1e-4).sum()}")

# --- 1. components
in_leaf = set()
for lf in b.leafs:
    if lf[1] >= 0 and not lf[0] & ck.CONTENTS_SOLID:
        in_leaf.update(b.leaffaces[lf[6]:lf[6] + lf[7]])
m0 = b.models[0]
insts = []  # (face, key, normal, pts ccw-from-front?)
for fi in range(m0[10], min(m0[10] + m0[11], len(b.faces))):
    f = b.faces[fi]
    if f[6] >= 0 or f[4] < 3 or fi not in in_leaf:
        continue
    name, flags = b.face_material(fi)
    kind, _ = mats.classify(name, flags)
    if kind is None:
        continue
    pts = b.face_points(fi)
    pl = b.planes[f[0]]
    n = np.array(pl[:3], dtype=np.float64)
    if np.abs(pts @ n - pl[3]).max() > 0.5 or not ck.fan_clockwise(pts, n):
        continue
    insts.append((fi, f[0], pts))
    if kind == 2:
        insts.append((fi, f[0] ^ 1, pts[::-1].copy()))

bykey = defaultdict(list)
for k, it in enumerate(insts):
    bykey[it[1]].append(k)
comp_of = {}
comps = []  # list of (key, [inst ids], outline edges [(p,q)])


def area(pts):
    s = np.zeros(3)
    for k in range(1, len(pts) - 1):
        s += np.cross(pts[k] - pts[0], pts[k + 1] - pts[0])
    return 0.5 * np.linalg.norm(s)


for key, ids in bykey.items():
    directed = defaultdict(list)
    for k in ids:
        pts = insts[k][2]
        for e in range(len(pts)):
            a, c = pts[e], pts[(e + 1) % len(pts)]
            directed[(tuple(a), tuple(c))].append((k, e))
    parent = {k: k for k in ids}

    def root(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x
    interior = set()
    for (a, c), lst in directed.items():
        rev = directed.get((c, a))
        if not rev or len(lst) != 1 or len(rev) != 1 or lst[0][0] == rev[0][0]:
            continue
        interior.add(lst[0])
        parent[root(lst[0][0])] = root(rev[0][0])
    groups = defaultdict(list)
    for k in ids:
        groups[root(k)].append(k)
    for g in groups.values():
        out = []
        for k in g:
            pts = insts[k][2]
            for e in range(len(pts)):
                if (k, e) not in interior:
                    out.append((pts[e], pts[(e + 1) % len(pts)]))
        ci = len(comps)
        comps.append((key, g, out))
        for k in g:
            comp_of.setdefault(insts[k][0], []).append(ci)

sizes = np.array([len(c[1]) for c in comps])
areas = np.array([sum(area(insts[k][2]) for k in c[1]) for c in comps])
print(f"{len(insts)} face instances in {len(comps)} components; single-face components {np.sum(sizes == 1)}; "
      f"faces in multi-face components {sizes[sizes > 1].sum()} ({sizes[sizes > 1].sum() / sizes.sum():.1%}); "
      f"area in multi-face components {areas[sizes > 1].sum() / areas.sum():.1%}; largest {sizes.max()} faces")
for lim in (1, 2, 4, 8, 16, 64):
    print(f"  components of <= {lim} faces: {np.sum(sizes <= lim)}  area share {areas[sizes <= lim].sum() / areas.sum():.1%}")

# --- 3. wall-skipped outline edges in single-leaf clusters


def seg_poly_dist(a, c, poly, n):
    # approximate: sample the segment, distance to the convex polygon in its plane
    u = poly[1] - poly[0]
    u /= np.linalg.norm(u)
    v = np.cross(n, u)
    P = np.stack([poly @ u, poly @ v], 1)
    if np.sum(np.cross(np.roll(P, -1, 0) - P, np.roll(P, -2, 0) - np.roll(P, -1, 0))) < 0:
        P = P[::-1]
    best = 1e9
    for t in np.linspace(0, 1, 33):
        x = a + (c - a) * t
        q = np.array([x @ u, x @ v])
        dmax = -1e9
        for i in range(len(P)):
            e = P[(i + 1) % len(P)] - P[i]
            le = np.linalg.norm(e)
            if le < 1e-9:
                continue
            dmax = max(dmax, -(e[0] * (q - P[i])[1] - e[1] * (q - P[i])[0]) / le)
        best = min(best, max(dmax, 0.0))
    return best


n_out = n_wall = n_wall_portal = 0
on_wall = {True: 0, False: 0}
on_wall_portal = {True: 0, False: 0}
for c, ls in cl_leaves.items():
    if len(ls) != 1 or b.leafs[ls[0]][0] & ck.CONTENTS_SOLID:
        continue
    li = ls[0]
    lf = b.leafs[li]
    planes = leafplanes.get(li, [])
    cs = set()
    for fi in b.leaffaces[lf[6]:lf[6] + lf[7]]:
        cs.update(comp_of.get(fi, []))
    pports = cl_portals.get(c, [])
    for ci in cs:
        for a, e in comps[ci][2]:
            n_out += 1
            for n, d, _ in planes:
                if d - n @ a >= 0 and d - n @ e >= 0:  # on the wall or outside (no tolerance)
                    n_wall += 1
                    if max(d - n @ a, d - n @ e) <= 0.02:
                        ax = np.count_nonzero(np.abs(n) == 1.0) == 1
                        on_wall[ax] += 1
                        near = False
                        for pts in pports:
                            if np.abs(pts @ n - d).max() < 2e-2 and seg_poly_dist(a, e, pts, n) < 2e-2:
                                near = True
                                break
                        if near:
                            on_wall_portal[ax] += 1
                    break
print(f"single-leaf clusters: {n_out} outline edges listed; {n_wall} lie on or outside a leaf wall (skipped by "
      f"the cover test); of those within 0.02 of the wall plane (on it): axial {on_wall[True]}, non-axial {on_wall[False]}; "
      f"of those, within 0.02 of a portal of that leaf on that plane: axial {on_wall_portal[True]}, non-axial {on_wall_portal[False]}")
