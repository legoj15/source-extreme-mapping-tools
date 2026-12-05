"""Refutation probe (scratch): ClipLeft (occluders.cpp:312-328) run with a clip line through (or within
rounding of) a vertex emits near-duplicate points whose short edges have noise directions. SegHitsGrown
(:342-372) treats every edge longer than 1e-12 as a half-plane; a noise-direction edge then cuts the
polygon, so an outline edge through the middle of C is reported as missing C grown by 0.1."""
import math, random

def cross2(a, b): return a[0]*b[1]-a[1]*b[0]
def sub(a, b): return (a[0]-b[0], a[1]-b[1])

def clip_left(p, a, b):
    out = []
    e = sub(b, a); n = len(p)
    for i in range(n):
        c, d = p[i], p[(i+1) % n]
        sc, sd = cross2(e, sub(c, a)), cross2(e, sub(d, a))
        if sc >= 0: out.append(c)
        if (sc >= 0) != (sd >= 0):
            t = sc/(sc-sd)
            out.append((c[0]+(d[0]-c[0])*t, c[1]+(d[1]-c[1])*t))
    return out

def seg_hits_grown(a, b, c, grow):
    t0, t1 = 0.0, 1.0
    d = sub(b, a)
    for i in range(len(c)):
        p, q = c[i], c[(i+1) % len(c)]
        e = sub(q, p); ln = math.hypot(*e)
        if ln < 1e-12: continue
        nx, ny = e[1]/ln, -e[0]/ln
        lim = nx*p[0]+ny*p[1]+grow
        pp = nx*d[0]+ny*d[1]
        qq = lim-(nx*a[0]+ny*a[1])
        if pp == 0:
            if qq < 0: return False
            continue
        r = qq/pp
        if pp < 0: t0 = max(t0, r)
        else: t1 = min(t1, r)
        if t0 > t1: return False
    return True

random.seed(1)
found = 0
tries = 0
for trial in range(200000):
    tries += 1
    ox, oy = random.uniform(-9000, 9000), random.uniform(-9000, 9000)
    s = random.uniform(5, 200)
    # a convex quad, CCW
    P = [(ox, oy), (ox+s, oy+random.uniform(-1,1)), (ox+s+random.uniform(-1,1), oy+s), (ox+random.uniform(-1,1), oy+s)]
    v = P[1]
    # clip line through v (as computed: from v in a random direction that keeps most of P on the left)
    ang = math.atan2(P[2][1]-v[1], P[2][0]-v[0]) + random.uniform(0.05, 1.2)
    dvec = (math.cos(ang), math.sin(ang))
    a = (v[0]-dvec[0]*1e7*random.random(), v[1]-dvec[1]*1e7*random.random())
    b = (v[0]+dvec[0]*1e7, v[1]+dvec[1]*1e7)
    # line through v as rounding gives it: a and b far away, so the line passes v within ~1e-9
    C = clip_left(P, a, b)
    if len(C) < 3: continue
    # area sanity like CoverCommon
    area = 0.5*sum(cross2(C[i], C[(i+1) % len(C)]) for i in range(len(C)))
    if abs(area) < 1e-6: continue
    # short edges with direction off the polygon's turning order
    bad = False
    for i in range(len(C)):
        e = sub(C[(i+1) % len(C)], C[i]); ln = math.hypot(*e)
        if 1e-12 <= ln < 1e-6:
            bad = True
    if not bad: continue
    # probe: a segment straight through the centroid, far from any edge
    cx = sum(q[0] for q in C)/len(C); cy = sum(q[1] for q in C)/len(C)
    seg_a, seg_b = (cx-1.0, cy), (cx+1.0, cy)
    if not seg_hits_grown(seg_a, seg_b, C, 0.1):
        found += 1
        if found <= 3:
            print("COUNTEREXAMPLE trial", trial)
            print("  polygon after clip:", [(f"{x:.12f}", f"{y:.12f}") for x, y in C])
            for i in range(len(C)):
                e = sub(C[(i+1) % len(C)], C[i]); print(f"   edge {i} length {math.hypot(*e):.3e} dir {math.degrees(math.atan2(e[1], e[0])):.1f}")
            print("  segment through the centroid", seg_a, seg_b, "-> SegHitsGrown false (outline edge 'clear of C')")
print(f"{found} counterexamples in {tries} trials")
