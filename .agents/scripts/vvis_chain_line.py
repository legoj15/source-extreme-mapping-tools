#!/usr/bin/env python3
r"""Does any straight line pass through the portal chain vvis -trace dumped?

vvis_optix -trace A B writes MAP.lin: the first portal chain the default flow follows from
cluster A into cluster B, one pass winding per step. A pass winding that survives to B does not
prove that A sees B: the flow clips each window only against the source and the previous pass,
never against the whole chain, so it can keep a chain no line runs through (portal-flow slack).
This script answers the question for the chain itself, on the portal file's own windings.

It matches each dumped winding to the .prt portal it lies on (the one that joins the current
cluster to the next), orients each portal toward the next cluster (checked in the BSP), and then
asks: is there a line that pierces every portal, each toward the next cluster? For a point A
fixed on one portal, the lines through A that pierce a convex polygon are the directions d with
sg * side(L(A, d), E) >= 0 for each of its edges E (Plucker side test), and
side(L(A, d), E) = d . (mE + dE x A) is linear in d, so one small LP (scipy, HiGHS) decides it
exactly: t(A) > 0 means a line exists through A, and the LP returns it. A runs over a grid on the
smallest portal of the chain. Prints, for the whole chain and for each prefix and suffix, the
best t found (in units of distance times |d|, |d_i| <= 1): t > 0 is a line (printed, with
whether the segment through the chain stays out of solid leaves); t = 0 everywhere on the grid
means no line through the chain was found. That is a search over A, not a proof; the prefixes and
suffixes show where the chain closes.

Usage:
  python -I .agents/scripts/vvis_chain_line.py --prt MAP.prt --lin MAP.lin --bsp MAP.bsp \
      --start A [--grid 60] [--no-parts]

  --start    the cluster -trace started from (its first argument)
  --grid     grid steps per triangle of the portal A runs over (default 60)
  --no-parts only the whole chain, not every prefix and suffix

Exit code: 0 a line was found through the whole chain, 1 none was found, 2 an input error.
Needs numpy and scipy. Used for #189 (docs/vvis_mergeflow.md).
"""
import argparse
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import linprog

sys.path[:0] = [str(Path(__file__).resolve().parent)]  # python -I drops the script's folder
import vvis_occluder_check as oc  # noqa: E402


def read_lin(path):
    """The pass windings of a -trace .lin (DumpPortalTrace in flow.cpp): the start cluster's
    centre, then per step mid, (point, mid) * n, the n points, the first point, mid; then the
    stop cluster's centre."""
    L = [np.array([float(v) for v in line.split()]) for line in open(path) if line.strip()]
    frames, i = [], 1
    while i < len(L) - 1:
        M = L[i]
        for n in range(1, 65):
            if i + 3 * n + 2 >= len(L):
                raise ValueError(f"{path}: cannot parse the step at line {i + 1}")
            pts = [L[i + 1 + 2 * k] for k in range(n)]
            if (all(np.array_equal(L[i + 2 + 2 * k], M) for k in range(n))
                    and all(np.array_equal(L[i + 2 * n + 1 + k], pts[k]) for k in range(n))
                    and np.array_equal(L[i + 3 * n + 1], pts[0])
                    and np.array_equal(L[i + 3 * n + 2], M)):
                break
        else:
            raise ValueError(f"{path}: cannot parse the step at line {i + 1}")
        frames.append(np.array(pts))
        i += 3 * n + 3
    return frames


def plane_of(pts):
    n = np.zeros(3)
    for k in range(1, len(pts) - 1):
        n += np.cross(pts[k] - pts[0], pts[k + 1] - pts[0])
    n /= np.linalg.norm(n)
    return n, float(n @ pts[0])


def margin(poly, n, x):
    """Signed distance of x (on poly's plane) inside convex poly, positive inside."""
    c = poly.mean(axis=0)
    best = 1e30
    for k in range(len(poly)):
        a, b = poly[k], poly[(k + 1) % len(poly)]
        if np.linalg.norm(b - a) < 1e-9:
            continue
        m = np.cross(n, b - a)
        m /= np.linalg.norm(m)
        if m @ (c - a) < 0:
            m = -m
        best = min(best, m @ (x - a))
    return best


def chain_portals(prt, frames, bsp, cur):
    """[(winding, normal toward the next cluster, portal index)], cluster sequence."""
    lo = np.array([p.min(axis=0) for _a, _b, p in prt])
    hi = np.array([p.max(axis=0) for _a, _b, p in prt])
    out, seq = [], [cur]
    for step, w in enumerate(frames):
        near = np.nonzero(np.all((lo <= w.min(axis=0) + 0.1) & (hi >= w.max(axis=0) - 0.1), axis=1))[0]
        best = None
        for idx in near:
            c0, c1, pts = prt[idx]
            if cur not in (c0, c1):
                continue
            n, d = plane_of(pts)
            if np.max(np.abs(w @ n - d)) > 0.1:
                continue
            m = min(margin(pts, n, p) for p in w)
            if m > -0.1 and (best is None or m > best[0]):
                best = (m, idx)
        if best is None:
            raise ValueError(f"step {step}: no portal of cluster {cur} holds the dumped winding")
        idx = best[1]
        c0, c1, pts = prt[idx]
        nxt = c1 if c0 == cur else c0
        n, _ = plane_of(pts)
        cen = pts.mean(axis=0)
        plus = bsp.leafs[bsp.point_leaf(tuple(cen + n * 0.5))][1]
        minus = bsp.leafs[bsp.point_leaf(tuple(cen - n * 0.5))][1]
        if minus == nxt or (plus != nxt and plus == cur):
            n = -n
        out.append((pts, n, idx))
        cur = nxt
        seq.append(cur)
    return out, seq


def edge_rows(polys):
    rows = []  # (polygon, sign, dE, mE, |dE|)
    for k, (pts, n, _i) in enumerate(polys):
        cen = pts.mean(axis=0)
        for j in range(len(pts)):
            a, b = pts[j], pts[(j + 1) % len(pts)]
            dE, mE = b - a, np.cross(a, b)
            L = np.linalg.norm(dE)
            if L < 1e-9:
                continue
            ref = n @ mE + dE @ np.cross(cen, n)  # the line along n through the centre is inside
            rows.append((k, 1.0 if ref > 0 else -1.0, dE, mE, L))
    return rows


def best_line(polys, grid):
    """(max t over the grid, A, d) for lines through every polygon; A on the smallest one."""
    def area(p):
        return 0.5 * np.linalg.norm(sum(np.cross(p[j] - p[0], p[j + 1] - p[0]) for j in range(1, len(p) - 1)))
    k0 = int(np.argmin([area(p) for p, _n, _i in polys]))
    pts = polys[k0][0]
    rows = [r for r in edge_rows(polys) if r[0] != k0]   # A is inside polygon k0 by construction
    G = np.array([np.concatenate([-sg * (mE) / L, [1.0]]) for _k, sg, dE, mE, L in rows])
    dEs = np.array([dE for _k, _s, dE, _m, _L in rows])
    sgL = np.array([sg / L for _k, sg, _d, _m, L in rows])
    best = (0.0, None, None)
    for tri in range(1, len(pts) - 1):
        for i in range(grid + 1):
            for j in range(grid + 1 - i):
                a, b = (i + 1 / 6) / (grid + 0.5), (j + 1 / 6) / (grid + 0.5)
                A = pts[0] + (pts[tri] - pts[0]) * a + (pts[tri + 1] - pts[0]) * b
                # sg * d.(mE + dE x A) >= t * L
                Aub = G.copy()
                Aub[:, :3] -= sgL[:, None] * np.cross(dEs, A)
                r = linprog([0, 0, 0, -1], A_ub=Aub, b_ub=np.zeros(len(rows)),
                            bounds=[(-1, 1)] * 3 + [(None, 1e4)], method="highs")
                if r.status == 0 and r.x[3] > best[0] + 1e-12:
                    best = (r.x[3], A, r.x[:3])
    return best


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--prt", required=True)
    ap.add_argument("--lin", required=True)
    ap.add_argument("--bsp", required=True)
    ap.add_argument("--start", type=int, required=True)
    ap.add_argument("--grid", type=int, default=60)
    ap.add_argument("--no-parts", action="store_true")
    args = ap.parse_args()
    try:
        prt = oc.read_prt(args.prt)
        frames = read_lin(args.lin)
        bsp = oc.Bsp(args.bsp)
        polys, seq = chain_portals(prt, frames, bsp, args.start)
    except (OSError, ValueError, IndexError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    print(f"chain of {len(polys)} portals: clusters {' '.join(map(str, seq))}")
    print(f"portals (file order): {' '.join(str(i) for _p, _n, i in polys)}")
    t, A, d = best_line(polys, args.grid)
    if t > 0:
        d = d / np.linalg.norm(d)
        s = [((p.mean(axis=0) - A) @ d) for p, _n, _i in polys]
        P, Q = A + d * (min(s) - 1), A + d * (max(s) + 1)
        mg = [margin(p, n, A + d * (((p[0] - A) @ n) / (d @ n))) for p, n, _i in polys]
        print(f"LINE through the whole chain: t {t:.4g}, point {A.round(3).tolist()}, direction "
              f"{d.round(6).tolist()}; inside every portal by at least {min(mg):.4g}; "
              f"segment {P.round(2).tolist()} -> {Q.round(2).tolist()} "
              f"{'runs through solid' if bsp.segment_in_solid(tuple(P), tuple(Q)) else 'stays out of solid leaves'}")
    else:
        print(f"no line through the whole chain on the grid ({args.grid} steps per triangle)")
    if not args.no_parts:
        N = len(polys)
        for k in range(2, N):
            tp = best_line(polys[:k], args.grid)[0]
            print(f"  portals 0..{k - 1}: best t {tp:.4g}")
            if tp <= 0:
                break
        for k in range(2, N):
            ts = best_line(polys[N - k:], args.grid)[0]
            print(f"  portals {N - k}..{N - 1}: best t {ts:.4g}")
            if ts <= 0:
                break
    return 0 if t > 0 else 1


if __name__ == "__main__":
    sys.exit(main())
