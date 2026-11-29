#!/usr/bin/env python3
r"""Does any straight line pass through the portal chain vvis -trace dumped?

vvis_optix -trace A B writes MAP.lin: the FIRST portal chain the default flow follows from
cluster A into cluster B (one chain per direction; other chains that also reach B are not in the
file and are not checked here), one pass winding per step. A pass winding that survives to B
does not prove that A sees B: the flow clips each window only against the source and the
previous pass, never against the whole chain, so it can keep a chain no line runs through
(portal-flow slack). This script answers the question for that chain, on the portal file's own
windings.

Chain: each dumped winding is matched to the .prt portal it lies on that joins the current
cluster to the next (a winding on an edge shared by two such portals is decided by which choice
lets the next winding continue the chain, with a warning). Every portal must be convex. Each
portal's normal toward the next cluster is taken from the .prt winding order, the way vvis
LoadPortals takes it, and checked in the BSP: points a small offset to either side of the
portal's centre (0.5 units, then 0.05, 0.005, 0.0005) must land in the current and the next
cluster. A portal where the two disagree, or where no offset settles it, stops the run (exit 2):
one misoriented portal would make every true line look infeasible.

Line test: for a point A on one portal k0 (a start portal, below), the lines through A that pierce every portal
along its normal are the directions d (scaled so d . n0 = 1) with sg * side(L(A, d), E) >= 0 for
every edge E of every portal, k0's own included (Plucker side test;
side(L(A, d), E) = d . (mE + dE x A) is linear in d). One LP finds the best d:
t(A) = max over d of the smallest of those terms over |dE|, which for a line crossing portal k at
X_k is (d . n_k) times how far X_k is inside the edge (world units when d . n_k = 1). t(A) > 0 is
a line (checked again with the geometry); t(A) <= 0 means none through A. A branch and bound
over k0 decides it for every A: moving A by delta changes t by at most sqrt(3) R |delta|, where
R bounds |d| (derived from the geometry when some portal lies off k0's plane, which then covers
every line; --slope otherwise), so a triangle of k0 is ruled out when its centre's t plus that
bound is <= 0, and is split in four otherwise. Up to four start portals are tried, the cheapest (least area times
R^2) first, with growing budgets; any of them settles it. The last line says which result it is: a line;
no line, every point of k0 ruled out (exact up to floating point and the LP's 1e-7 tolerance; a line
that only grazes a portal's edge, with zero clearance, counts as none);
or no line found within the budgets (see --max-lps), with the largest t a missed line could have and the
smallest cell reached. An LP the solver does not finish leaves its cell unknown (never ruled out),
so a cell still unknown when the search stops makes the result "not ruled out". When no portal
lies wholly off k0's plane, |d| <= --slope is an assumption, and "every point ruled out" then
holds only for lines steeper than that (exit 3, not 1). A line found is printed with the segment
from its first portal crossing to its last and whether that segment touches a solid leaf. For a chain with no line, every prefix and suffix is tried too, to show
where the chain closes. --selftest runs synthetic chains for the line search and the checks.

Usage:
  python -I .agents/scripts/vvis_chain_line.py --prt MAP.prt --lin MAP.lin --bsp MAP.bsp \
      --start A [--max-lps 200000] [--slope 1000] [--no-parts]
  python -I .agents/scripts/vvis_chain_line.py --selftest

  --start    the cluster -trace started from (its first argument)
  --max-lps  the last budget per start portal (chain, prefix or suffix); up to
             4 start portals x (1,000 + 10,000 + max-lps) LPs in all, plus
             the first fan of each start portal (its vertex count less two)
  --slope    bound on |d| (d . n0 = 1) for a start portal no other portal lies off
  --no-parts only the whole chain, not every prefix and suffix

Exit code: 0 a line was found through the whole chain, 1 no line (every start point ruled out,
with |d| bounded from the geometry), 3 no line found but not ruled out (the search stopped
first, an LP failed on a cell it could not split further, or the start point was ruled out only
within the assumed --slope), 2 an input error or a chain that cannot be checked
(fewer than 2 portals, a non-convex portal, an orientation the BSP does not confirm);
--selftest: 0 all pass, 1 not. Needs numpy and scipy. Used for #189 (docs/vvis_mergeflow.md).
"""
import argparse
import heapq
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import linprog

sys.path[:0] = [str(Path(__file__).resolve().parent)]  # python -I drops the script's folder
import vvis_occluder_check as oc  # noqa: E402

PROBE_OFFSETS = (0.5, 0.05, 0.005, 0.0005)
TIE = 1e-3          # two portals hold a winding equally well when their margins are this close


class ChainError(Exception):
    """The chain cannot be checked; exit 2."""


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


def fan_normal(pts):
    n = np.zeros(3)
    for k in range(1, len(pts) - 1):
        n += np.cross(pts[k] - pts[0], pts[k + 1] - pts[0])
    return n


def plane_of(pts):
    n = fan_normal(pts)
    ln = np.linalg.norm(n)
    if ln < 1e-12:
        raise ChainError("a portal winding has no area")
    n /= ln
    return n, float(n @ pts[0])


def polygon_area(p):
    return 0.5 * np.linalg.norm(fan_normal(p))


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


def is_convex(pts, tol=1e-6):
    """Every turn of the winding goes the same way round its plane (collinear points allowed)."""
    n, _ = plane_of(pts)
    turns = [np.cross(pts[k] - pts[k - 1], pts[(k + 1) % len(pts)] - pts[k]) @ n for k in range(len(pts))]
    scale = max(np.linalg.norm(pts[k] - pts[k - 1]) for k in range(len(pts))) ** 2
    return min(turns) >= -tol * scale or max(turns) <= tol * scale


def prt_normal_into(pts, c0, c1, nxt):
    """The normal pointing into nxt as vvis LoadPortals derives it from the .prt winding:
    PlaneFromWinding's normal (p0 - p1) x (p2 - p1) points into c0 (the backward portal's
    plane); the forward portal, into c1, takes its negative."""
    n = np.cross(pts[0] - pts[1], pts[2] - pts[1])
    if np.linalg.norm(n) < 1e-12:
        n = -fan_normal(pts)  # PlaneFromWinding's fallback has the same orientation
    n = n / np.linalg.norm(n)
    return n if nxt == c0 else -n


def orient(pts, cur, nxt, n, cluster_at):
    """Check the normal n (toward nxt) in the BSP: the probes at the portal's centre must land
    in nxt in front and cur behind at some offset. Returns a description; raises ChainError."""
    cen = pts.mean(axis=0)
    seen = []
    for off in PROBE_OFFSETS:
        front, back = cluster_at(cen + n * off), cluster_at(cen - n * off)
        seen.append(f"{off:g}: front {front} back {back}")
        if front == nxt and back == cur:
            return f"probe {off:g}: front in {nxt}, back in {cur}"
        if front == cur and back == nxt:
            raise ChainError(f"the .prt winding points into {cur}, the BSP says {nxt} is in front "
                             f"(probe {off:g})")
    raise ChainError(f"no probe offset lands in {cur} and {nxt} ({'; '.join(seen)})")


def holds(prt, idx, w):
    """How far winding w lies inside .prt portal idx (None when off its plane)."""
    pts = prt[idx][2]
    n, d = plane_of(pts)
    if np.max(np.abs(w @ n - d)) > 0.1:
        return None
    return min(margin(pts, n, p) for p in w)


def match_chain(prt, frames, cur, warn):
    """[(portal index, next cluster)] for the dumped windings, starting in cluster cur."""
    lo = np.array([p.min(axis=0) for _a, _b, p in prt])
    hi = np.array([p.max(axis=0) for _a, _b, p in prt])

    def candidates(c, w):
        near = np.nonzero(np.all((lo <= w.min(axis=0) + 0.1) & (hi >= w.max(axis=0) - 0.1), axis=1))[0]
        out = []
        for idx in near:
            c0, c1, _pts = prt[idx]
            if c not in (c0, c1):
                continue
            m = holds(prt, idx, w)
            if m is not None and m > -0.1:
                out.append((m, int(idx), c1 if c0 == c else c0))
        return sorted(out, reverse=True)

    chain = []
    for step, w in enumerate(frames):
        cands = candidates(cur, w)
        if not cands:
            raise ChainError(f"step {step}: no portal of cluster {cur} holds the dumped winding")
        pick = cands[0]
        tied = [c for c in cands if c[0] >= cands[0][0] - TIE]
        if len(tied) > 1:
            # prefer the portal whose next cluster has a portal holding the next winding
            if step + 1 < len(frames):
                ok = [c for c in tied if candidates(c[2], frames[step + 1])]
            else:
                ok = tied[:1]
            pick = ok[0] if len(ok) == 1 else tied[0]
            warn(f"step {step}: the winding lies on {len(tied)} portals of cluster {cur} within {TIE} "
                 f"({', '.join(f'{i} into {c} by {m:.4g}' for m, i, c in tied)}); took {pick[1]} into "
                 f"{pick[2]}" + ("" if len(ok) == 1 else " (the next winding does not decide it)"))
        chain.append((pick[1], pick[2]))
        cur = pick[2]
    return chain


def chain_portals(prt, frames, bsp, cur, say=print):
    """[(winding, normal toward the next cluster, portal index)], cluster sequence."""
    chain = match_chain(prt, frames, cur, lambda m: say(f"warning: {m}"))

    def cluster_at(p):
        leaf = bsp.leafs[bsp.point_leaf(tuple(p))]
        return -1 if leaf[0] & oc.CONTENTS_SOLID else leaf[1]
    polys, seq = [], [cur]
    for step, (idx, nxt) in enumerate(chain):
        c0, c1, pts = prt[idx]
        if not is_convex(pts):
            raise ChainError(f"step {step}: portal {idx} ({c0}, {c1}) is not convex")
        n = prt_normal_into(pts, c0, c1, nxt)
        say(f"  step {step}: portal {idx} ({c0}, {c1}) into {nxt}: {orient(pts, cur, nxt, n, cluster_at)}")
        polys.append((pts, n, idx))
        cur = nxt
        seq.append(cur)
    return polys, seq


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


def verify(A, d, polys):
    """The smallest margin by which the line A + s d passes inside each polygon, crossing it
    along its normal (negative when it misses one or crosses one backward)."""
    worst = np.inf
    for p, n, _i in polys:
        dn = d @ n
        if dn <= 0:
            return -np.inf
        worst = min(worst, margin(p, n, A + d * (((p[0] - A) @ n) / dn)))
    return worst


def slope_bound(polys, k0):
    """An upper bound R on |d| for every line that crosses polygon k0 with d . n0 = 1 and also
    passes polygon k: when k lies wholly on one side of k0's plane, at least h from it, and no
    two vertices of k0 and k are farther apart than D, then |d| <= D / h. The smallest such bound
    over the chain, or None when every other polygon touches k0's plane."""
    p0, n0 = polys[k0][0], polys[k0][1]
    best = None
    for k, (pts, _n, _i) in enumerate(polys):
        if k == k0:
            continue
        s = (pts - p0[0]) @ n0
        h = s.min() if s.min() > 0 else (-s.max() if s.max() < 0 else 0.0)
        if h <= 1e-9:
            continue
        D = max(np.linalg.norm(a - b) for a in p0 for b in pts)
        best = D / h if best is None else min(best, D / h)
    return best


def best_line(polys, max_lps=200000, rho_min=1e-7, slope=None, starts=4):
    """Any line through every polygon? Searches from up to `starts` start portals (the cheapest
    by area times R^2 first) with growing budgets, 1,000 LPs each, then 10,000, then max_lps:
    a line found or every point ruled out from any start portal settles it. Otherwise the
    attempt with the smallest bound is returned. The dict is search_from's, with lps and lp_failed
    the totals over every attempt."""
    if len(polys) < 2:
        raise ChainError(f"a chain of {len(polys)} portal(s) has nothing to test")
    Rs = [slope_bound(polys, k) for k in range(len(polys))]
    order = sorted(range(len(polys)),
                   key=lambda k: polygon_area(polys[k][0]) * (Rs[k] or float(slope or 1000.0)) ** 2)[:starts]
    total, failed, best, assumed = 0, 0, None, None
    any_exact = any(Rs[k] is not None for k in order)
    for budget in sorted({min(1000, max_lps), min(10000, max_lps), max_lps}):
        for k0 in order:
            if assumed is not None and Rs[k0] is None:
                continue  # an assumed-slope proof is in hand; only an exact one adds anything
            res = search_from(polys, k0, Rs[k0], budget, rho_min, slope)
            total += res["lps"]
            failed += res["lp_failed"]
            res["lps"], res["lp_failed"] = total, failed
            if res["found"] or (res["bound"] <= 0 and res["R_exact"]):
                return res
            if res["bound"] <= 0:
                # ruled out only within the assumed slope: keep looking for an exact proof
                assumed = assumed or res
                if not any_exact:
                    return res
                continue
            if best is None or res["bound"] < best["bound"]:
                best = res
    best = assumed or best
    best["lps"], best["lp_failed"] = total, failed
    return best


def exit_code(res):
    """0 a line, 1 ruled out with the geometric slope bound, 3 not ruled out (or only within the
    assumed slope)."""
    if res["found"]:
        return 0
    return 1 if res["bound"] <= 0 and res["R_exact"] else 3


def search_from(polys, k0, R, max_lps, rho_min, slope):
    """Branch and bound over the start point A on polygon k0 (see the module text).

    Cells that cannot be ruled out are split in four. For the first tenth of max_lps the next
    cell is taken alternately as the one with the best centre (finds a line soon when there is
    one) and the one with the largest upper bound, then only the latter (narrows the bound when
    there is none). Returns a dict: found, t (best centre), A, d, lps, bound (the largest t a
    missed line could have; 0 when every cell was ruled out, inf when a cell whose LP failed
    was left), rho (the smallest cell radius split or ruled out), lp_failed (LPs the solver did
    not finish; their cells count as unknown, ub = inf), R, R_exact, k0."""
    pts, n0 = polys[k0][0], polys[k0][1]
    R_exact = R is not None
    if R is None:
        R = float(slope or 1000.0)
    R = max(R, 1.0)
    L = np.sqrt(3.0) * R
    rows = edge_rows(polys)
    G = np.array([np.concatenate([-sg * mE / Le, [1.0]]) for _k, sg, _dE, mE, Le in rows])
    dEs = np.array([dE for _k, _s, dE, _m, _L in rows])
    sgL = np.array([sg / Le for _k, sg, _d, _m, Le in rows])
    A_eq = np.array([[n0[0], n0[1], n0[2], 0.0]])
    bounds = [(-R, R)] * 3 + [(None, None)]
    res = {"found": False, "t": -np.inf, "A": None, "d": None, "lps": 0, "bound": 0.0,
           "rho": np.inf, "lp_failed": 0, "R": R, "R_exact": R_exact, "k0": k0}

    def solve(A):
        Aub = G.copy()
        Aub[:, :3] -= sgL[:, None] * np.cross(dEs, A)
        r = linprog([0, 0, 0, -1], A_ub=Aub, b_ub=np.zeros(len(rows)), A_eq=A_eq, b_eq=[1.0],
                    bounds=bounds, method="highs")
        res["lps"] += 1
        if r.status != 0 or r.x is None or not np.all(np.isfinite(r.x)):
            res["lp_failed"] += 1
            return None, None  # unknown: says nothing about lines through A
        return r.x[3], r.x[:3]

    by_t, by_ub, done, serial = [], [], set(), [0]
    left = 0.0

    def visit(tri):
        c = tri.mean(axis=0)
        rho = max(np.linalg.norm(v - c) for v in tri)
        t, d = solve(c)
        if t is None:
            ub, t = np.inf, -np.inf  # cannot be ruled out; split it like any open cell
        else:
            if t > 1e-9 and verify(c, d, polys) > 0:
                res["found"] = True
                res["t"], res["A"], res["d"] = t, c, d  # the line found, not the best centre
                return
            if t > res["t"]:
                res["t"], res["A"], res["d"] = t, c, d
            ub = t + L * rho
        if ub > 0:
            item = (serial[0], rho, tri, ub)
            heapq.heappush(by_t, (-t, item))
            heapq.heappush(by_ub, (-ub, item))
            serial[0] += 1
        else:
            res["rho"] = min(res["rho"], rho)

    for j in range(1, len(pts) - 1):
        visit(np.array([pts[0], pts[j], pts[j + 1]]))
        if res["found"]:
            return res
    turn = 0
    while by_t or by_ub:
        # alternate while a line may still turn up early, then narrow the bound only
        mixed = res["lps"] < max_lps // 10
        heap = by_t if (mixed and turn % 2 == 0 and by_t) or not by_ub else by_ub
        turn += 1
        _key, (s, rho, tri, ub) = heapq.heappop(heap)
        if s in done:
            continue
        done.add(s)
        if rho < rho_min or res["lps"] >= max_lps:
            left = max(left, ub)
            continue
        res["rho"] = min(res["rho"], rho)
        a, b, c = tri
        ab, bc, ca = (a + b) / 2, (b + c) / 2, (c + a) / 2
        for sub in ((a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca)):
            visit(np.array(sub))
            if res["found"]:
                return res
    res["bound"] = left
    return res


def describe(res, polys):
    k0 = res["k0"]
    how = (f"|d| <= {res['R']:.4g} from the geometry, which every line through the chain meets"
           if res["R_exact"] else
           f"|d| <= {res['R']:.4g} assumed (no portal lies off the plane of portal {polys[k0][2]}): "
           f"lines within {np.degrees(np.arcsin(1 / res['R'])):.3g} degrees of that plane are not covered")
    failed = f"; {res['lp_failed']} LPs failed" if res.get("lp_failed") else ""
    if res["found"]:
        return f"line found ({res['lps']} LPs{failed})"
    if res["bound"] <= 0 and res["R_exact"]:
        return (f"no line: every point of portal {polys[k0][2]} ruled out ({res['lps']} LPs, cells down to "
                f"radius {res['rho']:.3g} units{failed}; {how}; exact up to floating point and the LP tolerance)")
    if res["bound"] <= 0:
        return (f"no line within the assumed slope only: every point of portal {polys[k0][2]} ruled out "
                f"({res['lps']} LPs, cells down to radius {res['rho']:.3g} units{failed}; {how})")
    why = ("cells whose LP failed were left unknown" if res["bound"] == np.inf else
           f"a line would have t <= {res['bound']:.3g}")
    return (f"no line found, not ruled out: {why} "
            f"(the search stopped after {res['lps']} LPs, cells down to radius {res['rho']:.3g} units{failed}; {how})")


def line_segment(A, d, polys):
    """The part of the line A + s d (d a unit vector) from its first portal crossing to its
    last: each crossing parameter is (p - A) . n / (d . n) on that portal's plane."""
    s = [((p[0] - A) @ n) / (d @ n) for p, n, _i in polys]
    return A + d * min(s), A + d * max(s)


def line_report(res, polys, in_solid):
    """The text for a found line; in_solid(P, Q) says whether segment P-Q touches solid."""
    A, d = res["A"], res["d"] / np.linalg.norm(res["d"])
    P, Q = line_segment(A, d, polys)
    return (f"LINE through the whole chain: t {res['t']:.4g}, point {A.round(3).tolist()}, direction "
            f"{d.round(6).tolist()}; inside every portal by at least {verify(A, d, polys):.4g}; "
            f"segment from the first crossing to the last {P.round(2).tolist()} -> {Q.round(2).tolist()} "
            f"{'runs through solid' if in_solid(tuple(P), tuple(Q)) else 'stays out of solid leaves'}")


# ---------------------------------------------------------------------------------------------
# self-test

def _quad(a, b, c, d):
    return np.array([a, b, c, d], dtype=float)


def _square_x(x, y0, y1, z0, z1):
    return _quad([x, y0, z0], [x, y1, z0], [x, y1, z1], [x, y0, z1])


def line_cases():
    """(name, polygons with the normal they must be crossed along, whether a line exists)."""
    X, Z = np.array([1.0, 0, 0]), np.array([0, 0, 1.0])
    return [
        # the only lines run in a strip 0.0003 wide along an edge of the start portal (k0):
        # (0, 0.00015, 0.15) -> (100, 0.50005, 0) -> (200, 0.99995, -0.15)
        ("edge_strip", [(_square_x(0, 0, 0.3, 0, 0.3), X),
                        (_square_x(100, 0.5, 0.5001, -1000, 1000), X),
                        (_square_x(200, 0.9999, 1.0, -1000, 1000), X)], True),
        # lines pass all three, but every one crosses the start portal (k0, normal +z) downward
        ("backward_only", [(_quad([125, -5, 0], [135, -5, 0], [135, 5, 0], [125, 5, 0]), Z),
                           (_square_x(100, -50, 50, -10, 10), X),
                           (_square_x(200, -50, 50, -30, -20), X)], False),
        # three aligned squares: the x axis passes them all with a unit to spare
        ("aligned", [(_square_x(x, -1, 1, -1, 1), X) for x in (0, 100, 200)], True),
    ]


def _segment_hits_box(P, Q, lo, hi):
    """Does segment P-Q meet the axis-aligned box lo..hi (slab test)?"""
    t0, t1 = 0.0, 1.0
    for k in range(3):
        dk = Q[k] - P[k]
        if abs(dk) < 1e-12:
            if P[k] < lo[k] or P[k] > hi[k]:
                return False
            continue
        a, b = (lo[k] - P[k]) / dk, (hi[k] - P[k]) / dk
        t0, t1 = max(t0, min(a, b)), min(t1, max(a, b))
    return t0 <= t1


def selftest():
    results = []

    def check(name, ok, text):
        results.append(ok)
        print(f"  {'PASS' if ok else 'FAIL'} {name}: {text}")

    for name, polys, want in line_cases():
        polys = [(p, n, i) for i, (p, n) in enumerate(polys)]
        res = best_line(polys)
        # a "none" must be a proof here, not a search that ran out
        check(name, res["found"] == want and (res["found"] or res["bound"] <= 0),
              f"expected {'a line' if want else 'none'}; {describe(res, polys)}")

    # a solver that never finishes must leave the chain "not ruled out" (exit 3), never exit 1
    global linprog
    real = linprog

    class _Failed:
        status, x = 4, None
    linprog = lambda *a, **k: _Failed()  # noqa: E731
    try:
        polys = [(p, n, i) for i, (p, n) in enumerate(dict((c[0], c[1]) for c in line_cases())["aligned"])]
        res = best_line(polys, max_lps=300)
        check("lp_fails", exit_code(res) == 3 and not res["found"] and res["lp_failed"] == res["lps"],
              f"exit {exit_code(res)}; {describe(res, polys)}")
    finally:
        linprog = real

    # a found line's segment must reach its last portal: a solid box across the line between
    # the edge strip's second and third portals (x 140..160) has to be reported
    polys = [(p, n, i) for i, (p, n) in enumerate(dict((c[0], c[1]) for c in line_cases())["edge_strip"])]
    res = best_line(polys)
    lo, hi = np.array([140.0, -1e4, -1e4]), np.array([160.0, 1e4, 1e4])
    text = line_report(res, polys, lambda P, Q: _segment_hits_box(np.array(P), np.array(Q), lo, hi)) \
        if res["found"] else "no line found"
    check("segment_reaches_solid", "runs through solid" in text, text)
    clear = line_report(res, polys, lambda P, Q: _segment_hits_box(np.array(P), np.array(Q),
                                                                      lo + [100, 0, 0], hi + [100, 0, 0])) \
        if res["found"] else "no line found"
    check("segment_past_last_portal_clear", "stays out of solid" in clear, clear)

    # one portal: nothing to test, must be an error, not "no line"
    try:
        best_line([(_square_x(0, -1, 1, -1, 1), np.array([1.0, 0, 0]), 0)])
        check("one_portal", False, "no error")
    except ChainError as e:
        check("one_portal", True, f"error: {e}")

    # orientation: a portal x = 0 from cluster 1 (x < 0) into cluster 2 (x > 0), with a third
    # cluster 3 in a 0.1-thick slab on the far side, so the 0.5 probe lands in 3 and 0.05 decides
    sq = _square_x(0, -1, 1, -1, 1)          # fan normal +x; vvis: into c1 is +x for (c0, c1)

    def slab(p):
        return 1 if p[0] < 0 else (2 if p[0] < 0.1 else 3)
    n = prt_normal_into(sq, 1, 2, 2)
    try:
        how = orient(sq, 1, 2, n, slab)
        check("orient_thin", n[0] > 0 and "0.05" in how, f"normal {n.round(3).tolist()}, {how}")
    except ChainError as e:
        check("orient_thin", False, f"error: {e}")
    # the same portal listed the other way round in the .prt: the same normal must come out
    n2 = prt_normal_into(sq[::-1], 2, 1, 2)
    check("orient_reversed_winding", np.allclose(n, n2), f"normal {n2.round(3).tolist()}")
    # a winding whose order disagrees with the BSP must stop the run
    try:
        orient(sq, 1, 2, -n, slab)
        check("orient_disagrees", False, "no error")
    except ChainError as e:
        check("orient_disagrees", True, f"error: {e}")
    # probes that never land in the two clusters must stop the run too

    def solid(p):
        return -1
    try:
        orient(sq, 1, 2, n, solid)
        check("orient_unresolved", False, "no error")
    except ChainError as e:
        check("orient_unresolved", True, "error: no offset settles it")
    # a non-convex winding is refused
    arrow = np.array([[0, 0, 0], [0, 2, 0], [0, 1, 1], [0, 2, 2], [0, 0, 2]], dtype=float)
    check("nonconvex", not is_convex(arrow) and is_convex(sq), "the arrow is refused, the square kept")
    print(f"selftest: {sum(results)} of {len(results)} pass")
    return 0 if all(results) else 1


# ---------------------------------------------------------------------------------------------

def analyse(polys, seq, bsp, args):
    print(f"chain of {len(polys)} portals: clusters {' '.join(map(str, seq))}")
    print(f"portals (file order): {' '.join(str(i) for _p, _n, i in polys)}")
    kw = {"max_lps": args.max_lps, "slope": args.slope}
    res = best_line(polys, **kw)
    if res["found"]:
        print(line_report(res, polys, bsp.segment_in_solid))
    else:
        print(f"no line through the whole chain; best t at a cell centre {res['t']:.4g}")
    if not args.no_parts and not res["found"]:
        # where the chain closes: the longest prefix and the longest suffix that still have a line
        N = len(polys)
        for parts in ([(0, k) for k in range(1, N - 1)], [(k, N - 1) for k in range(N - 2, 0, -1)]):
            for lo, hi in parts:
                sub = polys[lo:hi + 1]
                rp = best_line(sub, **kw)
                print(f"  portals {lo}..{hi}: "
                      f"{'line, t %.4g (%d LPs)' % (rp['t'], rp['lps']) if rp['found'] else describe(rp, sub)}")
                if not rp["found"]:
                    break
    print(f"result: {describe(res, polys)}")
    return exit_code(res)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--prt")
    ap.add_argument("--lin")
    ap.add_argument("--bsp")
    ap.add_argument("--start", type=int)
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--max-lps", type=int, default=200000)
    ap.add_argument("--slope", type=float, default=1000.0)
    ap.add_argument("--no-parts", action="store_true")
    args = ap.parse_args()
    if args.slope < 1.0:
        ap.error("--slope must be at least 1 (it bounds |d| with d . n0 = 1)")
    if args.selftest:
        return selftest()
    if None in (args.prt, args.lin, args.bsp, args.start):
        ap.error("--prt, --lin, --bsp and --start are required (or --selftest)")
    try:
        prt = oc.read_prt(args.prt)
        frames = read_lin(args.lin)
        if len(frames) < 2:
            raise ChainError(f"{args.lin} holds {len(frames)} step(s); a chain needs at least 2")
        bsp = oc.Bsp(args.bsp)
        print("orientation, per step (.prt winding order checked in the BSP):")
        polys, seq = chain_portals(prt, frames, bsp, args.start)
        return analyse(polys, seq, bsp, args)
    except Exception as e:  # anything after parsing is an error, never "no line"
        print(f"error: {type(e).__name__}: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
