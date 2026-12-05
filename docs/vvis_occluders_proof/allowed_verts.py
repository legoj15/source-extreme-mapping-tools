# Read-only: which displacements does the engine tessellate with vertices removed
# (ddispinfo_t.m_AllowedVerts bits cleared)? The engine sets m_ActiveVerts =
# m_AllowedVerts at map load (engine/disp_mapload.cpp) and TesselateDisplacement
# (public/disp_tesselate.h) skips inactive vertices: the drawn mesh is then not the
# full grid with alternating diagonals that occluders.cpp and the checker model.
import sys, struct
from collections import Counter

def lump(d, i):
    o, l, v, _ = struct.unpack_from("<iiii", d, 8 + 16 * i)
    return o, l

for path in sys.argv[1:]:
    d = open(path, "rb").read()
    o, l = lump(d, 26)
    n = l // 176
    fo, fl = lump(d, 7)
    stats = Counter()
    examples = []
    powers = {}
    for k in range(n):
        base = o + 176 * k
        power = struct.unpack_from("<i", d, base + 20)[0]
        mapface = struct.unpack_from("<H", d, base + 36)[0]
        bits = struct.unpack_from("<10I", d, base + 136)
        side = (1 << power) + 1
        nv = side * side
        cleared = [v for v in range(nv) if not (bits[v >> 5] >> (v & 31)) & 1]
        stats["disps"] += 1
        stats[f"power{power}"] += 1
        if cleared:
            stats["with_cleared"] += 1
            stats["cleared_verts"] += len(cleared)
            # interior (not on the grid boundary) vertices removed too?
            interior = [v for v in cleared if 0 < v % side < side - 1 and 0 < v // side < side - 1]
            if interior:
                stats["with_interior_cleared"] += 1
            if len(examples) < 5:
                examples.append((k, mapface, power, len(cleared), len(interior)))
    print(path)
    print("  ", dict(stats))
    for e in examples:
        print("   disp %d face %d power %d: %d vertices removed (%d interior)" % e)
