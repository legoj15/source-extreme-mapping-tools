"""Rough cost of C6 (exact-rational re-proof of one planar certificate) in Python Fractions.

One planar drop = two directions, each: side tests on ~27 window vertices, two cross-sections
(~28 crossing points each, the crossing t = dx/(dx-dy) of double inputs), two hulls, a convex
clip, a leaf clip and an outline test.  This times only the two cross-section hulls of one
direction with exact rationals from random double inputs: a lower bound on a certificate.
"""
import random, time
from fractions import Fraction as F

random.seed(1)


def rnd():
    return F(random.uniform(-8000.0, 8000.0))  # an exact double


def cross_points(S, T, n, d):
    out = []
    for s in S:
        ds = s[0] * n[0] + s[1] * n[1] + s[2] * n[2] - d
        for t in T:
            dt = t[0] * n[0] + t[1] * n[1] + t[2] * n[2] - d
            u = ds / (ds - dt)
            p = tuple(s[k] + (t[k] - s[k]) * u for k in range(3))
            out.append((p[0], p[1]))  # axial frame: projection drops z
    return out


def hull(pts):
    pts = sorted(set(pts))
    def cr(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, hi = [], []
    for p in pts:
        while len(lo) >= 2 and cr(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(hi) >= 2 and cr(hi[-2], hi[-1], p) <= 0:
            hi.pop()
        hi.append(p)
    return lo[:-1] + hi[:-1]


n = (F(0), F(0), F(1))
N = 200
t0 = time.perf_counter()
for _ in range(N):
    S = [(rnd(), rnd(), F(random.uniform(10, 500))) for _ in range(5)]
    W = [(rnd(), rnd(), F(random.uniform(5, 300))) for _ in range(5)]
    T = [(rnd(), rnd(), F(-random.uniform(10, 500))) for _ in range(5)]
    for d in (F(1, 4), F(-1, 4)):
        hull(cross_points(S, T, n, d) + cross_points(S, T, n, -d))
        hull(cross_points(W, T, n, d))
dt = (time.perf_counter() - t0) / N
print(f"{dt * 1e3:.1f} ms for the hulls of one direction (lower bound per certificate: x2 directions,"
      f" plus clip, leaf clip and outline test)")
print(f"1.6 M certificates (fightspace3 merge): >= {2 * dt * 1.6e6 / 3600:.1f} CPU hours")
