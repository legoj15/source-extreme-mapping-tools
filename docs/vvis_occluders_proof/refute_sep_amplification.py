"""Counterexample to design_restructure.md B1 + C1 (window error budget).

2D cross-section of a prismatic 3D chain (portals extruded along z, so every
separator plane of ClipToSeperators is vertical and the flow reduces to 2D).
Exact rationals throughout: no rounding anywhere, so every number below is a
geometric fact, not an artefact.

.prt windows (what the flow and the occluder test see):
  S on x = 0,   y in [0, 64]     (base portal, non-axial in the real map: its
                                   vertices sit up to 4.1e-3 off the dplane wall,
                                   the design's own measured eps_n)
  W on x = 16,  y in [0, 64]
  T on x = 500, y in [-4000, 4000] (raw portal)
True (dplane) openings: W', T' as above; S' is S moved +delta along its normal
(x = delta), delta = 0.004 (< the design's measured 4.1e-3).

The flow clips T by the separators of (S, W): T_clip = the y-range at x = 500
of lines through S and W.  The occluder slab is the plane x = 250 (a detail
wall face, delta_slab = 0), front toward -x, covering y in [C_lo - 0.101, big].
"""
from fractions import Fraction as F

delta = F(4, 1000)
a = F(64)
L1 = F(16)
XT = F(500)
XO = F(250)
XO2 = F(258)          # the wall's back face, for the reverse direction


def line_y(p, q, x):
    (x0, y0), (x1, y1) = p, q
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0)


# flow: separator-clipped T from the .prt S, W
t_lo = line_y((0, a), (L1, 0), XT)
t_hi = line_y((0, 0), (L1, a), XT)
print("T_clip y-range at x=500:", float(t_lo), float(t_hi))


# occluder test's C at the slab = conv(S u T_clip) n slab  n  conv(W u T_clip) n slab
def section(P, Q, x):
    ys = [line_y(p, q, x) for p in P for q in Q]
    return min(ys), max(ys)


S = [(F(0), F(0)), (F(0), a)]
W = [(L1, F(0)), (L1, a)]
T = [(XT, t_lo), (XT, t_hi)]
for xo, name in ((XO, "front face x=250"), (XO2, "back face x=258")):
    s1 = section(S, T, xo)
    s2 = section(W, T, xo)
    C = (max(s1[0], s2[0]), min(s1[1], s2[1]))
    edge = C[0] - F(101, 1000)          # face outline edge 0.101 below C: passes EPS_COVER 0.1
    true_y = line_y((delta, a), (L1, 0), xo)   # true line through S' top and W' bottom
    print(f"{name}: C = [{float(C[0]):.4f}, {float(C[1]):.4f}], outline edge at {float(edge):.4f}, "
          f"true sight line crosses at {float(true_y):.4f} -> {float(edge - true_y):.4f} below the edge (clear)")

true_t = line_y((delta, a), (L1, 0), XT)
print("true line reaches T at y =", float(true_t), "inside the raw portal T:", -4000 <= true_t <= 4000,
      "| outside T_clip by", float(t_lo - true_t))

# The design's C1 budget: r = eps_n * (3 + D/g), keep the window when r >= EPS_COVER
pts = S + W + T
D = max(((p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2) ** F(1, 2) if False else
        float(((p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2)) ** 0.5 for p in pts for q in pts)
g = float((XO - 0) - (XO - XT))       # min over S,T of d_S - d_T (S at 250 in front, T at 250 behind)
eps_n = 0.0041
r = eps_n * (3 + D / g)
print(f"C1: D = {D:.1f}, g = {g:.1f}, r = {r:.4f} -> {'kept' if r >= 0.1 else 'DROPPED'} (EPS_COVER 0.1)")
print("true error at the slab", float(XO and (line_y((0, a), (L1, 0), XO) - line_y((delta, a), (L1, 0), XO))),
      "= eps_n * shadow / L1 scale, not eps_n * (3 + D/g)")

# --- near plane (E5): corner radius of the near rectangle for VIEW_NEARZ = 7
import math
for name, hfov, aspect in (("4:3 fov 90", 90, 4 / 3), ("16:9 (hfov 106.26)", 106.26, 16 / 9),
                           ("21:9 (hfov 121.3)", 121.3, 21 / 9)):
    w = 7 * math.tan(math.radians(hfov / 2))
    h = w / aspect
    print(f"R_near {name}: {math.sqrt(49 + w * w + h * h):.2f}  (player eye to ceiling: 8 units standing and ducked)")
