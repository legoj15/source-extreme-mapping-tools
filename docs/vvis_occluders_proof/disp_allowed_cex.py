# Counterexample search: the heightfield proof (occluders.cpp H6-H8, design V1 4.4)
# models a displacement as its full grid with alternating diagonals and bounds each
# cell by its corners. The engine draws it with m_ActiveVerts = m_AllowedVerts
# (engine/disp_mapload.cpp) and TesselateDisplacementNode skips inactive vertices:
# a node's fan then joins the two active neighbours of an inactive edge vertex.
# Look for S, T, Q that pass the model's tests while the segment S..T crosses no
# triangle the engine draws.
import random, itertools
import numpy as np

P = 2                      # power: 5x5 vertices, nodes centred (1,1),(1,3),(3,1),(3,3)
N = (1 << P) + 1
CELL = 32.0                # world units per cell
EPS_H = 0.1
MARGIN = 0.1               # outline margin, world units

def ring(cx, cy):
    # the 8 boundary vertices of a leaf node, in winding order
    return [(cx-1, cy-1), (cx, cy-1), (cx+1, cy-1), (cx+1, cy), (cx+1, cy+1),
            (cx, cy+1), (cx-1, cy+1), (cx-1, cy)]

def engine_tris(active):
    tris = []
    for cx in range(1, N, 2):
        for cy in range(1, N, 2):
            r = [v for v in ring(cx, cy) if active[v]]
            for i in range(len(r)):
                tris.append(((cx, cy), r[i], r[(i + 1) % len(r)]))
    return tris

def pos(v, h):
    return np.array([v[0] * CELL, v[1] * CELL, h[v]])

def seg_hits_tri(a, b, t0, t1, t2):
    # exact enough for a search: Moller-Trumbore on the closed segment
    e1, e2 = t1 - t0, t2 - t0
    d = b - a
    p = np.cross(d, e2)
    det = e1 @ p
    if abs(det) < 1e-12:
        return False
    inv = 1.0 / det
    s = a - t0
    u = (s @ p) * inv
    if u < -1e-9 or u > 1 + 1e-9:
        return False
    q = np.cross(s, e1)
    v = (d @ q) * inv
    if v < -1e-9 or u + v > 1 + 1e-9:
        return False
    t = (e2 @ q) * inv
    return -1e-9 <= t <= 1 + 1e-9

def cells_at(x, y, grow):
    out = []
    for i in range(N - 1):
        for j in range(N - 1):
            if i * CELL - grow <= x <= (i + 1) * CELL + grow and j * CELL - grow <= y <= (j + 1) * CELL + grow:
                out.append((i, j))
    return out

def corners(c):
    i, j = c
    return [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)]

def model_ok(S, T, h):
    ext = (N - 1) * CELL
    for X in (S, T):
        if not (MARGIN <= X[0] <= ext - MARGIN and MARGIN <= X[1] <= ext - MARGIN):
            return None
        cs = cells_at(X[0], X[1], 0.011)
        if not cs or any(X[2] <= max(h[v] for v in corners(c)) + EPS_H for c in cs):
            return None
    for f in np.linspace(0.02, 0.98, 49):
        Q = S + (T - S) * f
        cs = cells_at(Q[0], Q[1], 0.011)
        if cs and all(Q[2] < min(h[v] for v in corners(c)) - EPS_H for c in cs):
            return f
    return None

random.seed(1)
found = 0
for trial in range(200000):
    h = {(x, y): random.choice([0.0, 100.0]) for x in range(N) for y in range(N)}
    active = {v: True for v in h}
    active[(1, 0)] = active[(3, 0)] = False      # a power-1 neighbour along y = 0
    tris = engine_tris(active)
    ext = (N - 1) * CELL
    S = np.array([random.uniform(0, ext), random.uniform(0, 1.5 * CELL), random.uniform(0, 130)])
    T = np.array([random.uniform(0, ext), random.uniform(0, 1.5 * CELL), random.uniform(0, 130)])
    f = model_ok(S, T, h)
    if f is None:
        continue
    if any(seg_hits_tri(S, T, pos(a, h), pos(b, h), pos(c, h)) for a, b, c in tris):
        continue
    found += 1
    print("HOLE: S", S.round(2), "T", T.round(2), "Q at fraction", round(f, 2))
    print("  heights row y=0..1:", [[h[(x, y)] for x in range(N)] for y in range(2)])
    if found >= 3:
        break
print("found", found)
