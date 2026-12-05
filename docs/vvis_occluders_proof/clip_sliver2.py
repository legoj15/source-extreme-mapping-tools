import math, random
exec(open("clip_sliver.py").read().split("random.seed(1)")[0])
random.seed(2)
short = 0; reversed_ = 0; worst = None
for trial in range(300000):
    ox, oy = random.uniform(-9000, 9000), random.uniform(-9000, 9000)
    s = random.uniform(5, 200)
    P = [(ox, oy), (ox+s, oy+random.uniform(-1,1)), (ox+s+random.uniform(-1,1), oy+s), (ox+random.uniform(-1,1), oy+s)]
    k = random.randrange(4); v = P[k]
    ang = random.uniform(0, 2*math.pi)
    dvec = (math.cos(ang), math.sin(ang))
    a = (v[0]-dvec[0]*1e7, v[1]-dvec[1]*1e7)
    b = (v[0]+dvec[0]*1e7, v[1]+dvec[1]*1e7)
    C = clip_left(P, a, b)
    if len(C) < 3: continue
    area = 0.5*sum(cross2(C[i], C[(i+1) % len(C)]) for i in range(len(C)))
    if abs(area) < 1e-6: continue
    n = len(C)
    for i in range(n):
        p0, p1, p2 = C[i-1], C[i], C[(i+1) % n]
        e = sub(p2, p1); ln = math.hypot(*e)
        if 1e-12 <= ln < 1e-6:
            short += 1
            # reflex test: the turn at either end of the short edge
            t1 = cross2(sub(p1, p0), sub(p2, p1)); t2 = cross2(sub(p2, p1), sub(C[(i+2) % n], p2))
            if t1 < 0 or t2 < 0:
                reversed_ += 1
                # how much of C does the short edge's half-plane cut away?
                nx, ny = e[1]/ln, -e[0]/ln
                lim = nx*p1[0]+ny*p1[1]+0.1
                cut = max(nx*q[0]+ny*q[1]-lim for q in C)
                if worst is None or cut > worst[0]: worst = (cut, C, i)
print("short edges", short, "with a reflex turn", reversed_)
if worst: print("largest depth by which a vertex of C lies outside a short edge's half-plane (pushed out 0.1):", worst[0])
