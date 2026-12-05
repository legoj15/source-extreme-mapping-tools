# Worst observed error of the CrossPoints arithmetic (double) against exact rationals,
# for grazing segments across the world box, plus the a-priori bound.
import random, math
from fractions import Fraction as F
random.seed(7)
u = 2.0**-53
X = 2.0**15
def f32(v):
    import struct
    return struct.unpack('f', struct.pack('f', v))[0]
def unit_f32():
    while True:
        n = [random.uniform(-1,1) for _ in range(3)]
        l = math.sqrt(sum(c*c for c in n))
        if l > 0.1: return [f32(c/l) for c in n]
worst = 0.0; worst_rel = 0.0
for it in range(4000):
    n = unit_f32(); d = f32(random.uniform(-X/2, X/2))
    # x in front by m, y behind by m', far apart along the plane (grazing)
    def pt_at(dist):
        # random point in box, then move along n to the wanted distance
        p = [random.uniform(-X, X) for _ in range(3)]
        cur = sum(a*b for a,b in zip(p,n)) - d
        nn = sum(c*c for c in n)
        return [a + (dist-cur)*b/nn for a,b in zip(p,n)]
    m = 0.05 + random.random()*0.01
    x = pt_at(m); y = pt_at(-m)
    if max(abs(c) for c in x+y) > X: continue
    # double computation as in occluders.cpp CrossPoints (e = 0)
    dx = (x[0]*n[0] + x[1]*n[1] + x[2]*n[2]) - d
    dy = (y[0]*n[0] + y[1]*n[1] + y[2]*n[2]) - d
    t = dx / (dx - dy)
    p = [x[i] + (y[i]-x[i])*t for i in range(3)]
    # exact
    Fx = [F(c) for c in x]; Fy = [F(c) for c in y]; Fn = [F(c) for c in n]; Fd = F(d)
    ex = sum(a*b for a,b in zip(Fx,Fn)) - Fd; ey = sum(a*b for a,b in zip(Fy,Fn)) - Fd
    te = ex/(ex-ey)
    pe = [Fx[i] + (Fy[i]-Fx[i])*te for i in range(3)]
    err = math.sqrt(sum(float(F(p[i]) - pe[i])**2 for i in range(3)))
    L = math.dist(x, y)
    worst = max(worst, err); worst_rel = max(worst_rel, err / L)
# a-priori bound: eps_dist ~ (3u)(sum|x_i n_i|) + u|.|, Delta t <= 3 eps_dist / D, point err <= L*Dt + 4u(|x|+L)
eps_dist = 4*u*(3*X) + u*X
D = 0.1
L = 2*math.sqrt(3)*X
bound = L*3*eps_dist/D + 4*u*(math.sqrt(3)*X + L)
print("observed worst point error %.3e (worst err/length %.3e)" % (worst, worst_rel))
print("eps_dist bound %.3e; a-priori point bound for L=%.0f, D=0.1: %.3e" % (eps_dist, L, bound))
