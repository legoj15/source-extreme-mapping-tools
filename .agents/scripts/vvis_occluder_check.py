#!/usr/bin/env python3
r"""Check that vvis -occluders removed no cluster pair a straight line connects.

Does not trust the flow's test: for every cluster pair the occluder run drops
(visible in the base BSP, not in the occluder BSP), it samples points in the two
clusters and traces the segments between them against what a player's view is
stopped by:
  * structural solid: the segment enters a solid leaf of the BSP tree;
  * the occluder faces as the engine draws them (the list vvis -occluderdump
    wrote): a planar face blocks a segment that crosses it from its front, or
    from either side when it is two-sided; a displacement is its full-power
    triangle grid (CCoreDispInfo's positions and diagonals), each triangle
    blocking from the side its winding faces. Back faces never block.
A segment that nothing blocks is a clear sight line: the pair was wrongly
removed.

Samples per cluster, in thirds: at random inside its leaves (not inside a solid
brush of the leaf, so not inside a detail brush); on its portals from the .prt
(nudged a quarter unit into the cluster), which is where the extreme sight lines
of a portal chain run; and a quarter unit in front of the parts of the faces drawn
in its leaves that lie in the cluster (what the cluster shows; a cluster that a
detail brush fills has only these). When the random draws find no point in a cluster, a fixed grid over its
leaf boxes, portals and faces is tried; a cluster where that finds none either is
solid (a detail brush fills it, and no part of a face drawn in it has air in
front: nothing is seen from it or of it), and its pairs are counted apart, not as
failures. A pair left without points any other way is printed as unchecked and
makes the exit code 2: an unchecked pair is not a pass.

Usage:
  python -I .agents/scripts/vvis_occluder_check.py --base BASE.bsp --occ OCC.bsp \
      --occluders LIST.txt [--prt MAP.prt] [--samples 24] [--seed 1] \
      [--max-pairs N] [--shard K/N] [--json OUT.json]

  --base       the map vis'd without -occluders
  --occ        the same map vis'd with -occluders (its geometry is used)
  --occluders  the file vvis -occluderdump wrote on the --occ run
  --prt        portal file (default: OCC.bsp with .prt)
  --samples    points per cluster (default 24; segments per pair = samples^2)
  --max-pairs  check at most N removed pairs, spread evenly (default: all)
  --shard      K/N: only every N-th pair from the K-th, for N runs side by side

Exit code: 0 every removed pair checked and no clear segment found; 2 at least
one pair was wrongly removed (each is printed with a clear segment), a pair could
not be checked, or a usage or read error. Pairs the occluder run gained are
counted, not judged: a gain is never a hole, and -mergeflow can gain (a window the
occluders drop changes which windows are merged further on).
Needs numpy.
"""
import argparse
import json
import math
import os
import random
import struct
import sys

import numpy as np

CONTENTS_SOLID = 1
L_PLANES, L_VIS, L_VERTS, L_NODES, L_FACES, L_LEAFS = 1, 4, 3, 5, 7, 10
L_EDGES, L_SURFEDGES, L_MODELS, L_LEAFBRUSHES, L_BRUSHES, L_BRUSHSIDES = 12, 13, 14, 17, 18, 19
L_DISPINFO, L_DISPVERTS = 26, 33
L_TEXINFO, L_LEAFFACES = 6, 16
SURF_NOT_DRAWN = 0x4 | 0x80 | 0x100 | 0x200 | 0x2   # sky, nodraw, hint, skip, sky2d


class Bsp:
    def __init__(self, path):
        with open(path, "rb") as f:
            self.data = f.read()
        if self.data[:4] != b"VBSP":
            raise ValueError(f"{path}: not a BSP")
        d = self.data
        self.planes = [struct.unpack_from("<4f", d, o) for o in self._recs(L_PLANES, 20)]
        self.verts = np.array([struct.unpack_from("<3f", d, o) for o in self._recs(L_VERTS, 12)],
                              dtype=np.float64)
        self.nodes = [struct.unpack_from("<3i", d, o) for o in self._recs(L_NODES, 32)]
        self.faces = [struct.unpack_from("<HBBihhh", d, o) for o in self._recs(L_FACES, 56)]
        lo, ll, lv = self._lump(L_LEAFS)
        lsz = 32 if lv == 1 else 56
        self.leafs = []
        for i in range(ll // lsz):
            o = lo + i * lsz
            contents, cluster, _ = struct.unpack_from("<ihh", d, o)
            mins = struct.unpack_from("<3h", d, o + 8)
            maxs = struct.unpack_from("<3h", d, o + 14)
            flf, nlf, flb, nlb = struct.unpack_from("<4H", d, o + 20)
            self.leafs.append((contents, cluster, mins, maxs, flb, nlb, flf, nlf))
        lo, ll, _ = self._lump(L_LEAFFACES)
        self.leaffaces = struct.unpack_from(f"<{ll // 2}H", d, lo)
        self.texflags = [struct.unpack_from("<i", d, o + 64)[0] for o in self._recs(L_TEXINFO, 72)]
        self.edges = [struct.unpack_from("<2H", d, o) for o in self._recs(L_EDGES, 4)]
        so, sl, _ = self._lump(L_SURFEDGES)
        self.surfedges = struct.unpack_from(f"<{sl // 4}i", d, so)
        self.models = [struct.unpack_from("<9f3i", d, o) for o in self._recs(L_MODELS, 48)]
        bo, bl, _ = self._lump(L_LEAFBRUSHES)
        self.leafbrushes = struct.unpack_from(f"<{bl // 2}H", d, bo)
        self.brushes = [struct.unpack_from("<3i", d, o) for o in self._recs(L_BRUSHES, 12)]
        self.brushsides = [struct.unpack_from("<Hhhh", d, o) for o in self._recs(L_BRUSHSIDES, 8)]
        self.dispinfo = [(struct.unpack_from("<3f", d, o), struct.unpack_from("<3i", d, o + 12))
                         for o in self._recs(L_DISPINFO, 176)]
        self.dispverts = np.array([struct.unpack_from("<5f", d, o) for o in self._recs(L_DISPVERTS, 20)],
                                  dtype=np.float64).reshape(-1, 5)

    def _lump(self, i):
        o, l, v, _ = struct.unpack_from("<iiii", self.data, 8 + 16 * i)
        return o, l, v

    def _recs(self, i, size):
        o, l, _ = self._lump(i)
        return range(o, o + (l // size) * size, size)

    def vis_lump(self):
        o, l, _ = self._lump(L_VIS)
        return self.data[o:o + l]

    def face_points(self, fi):
        f = self.faces[fi]
        pts = []
        for k in range(f[4]):
            e = self.surfedges[f[3] + k]
            v = self.edges[e][0] if e >= 0 else self.edges[-e][1]
            pts.append(self.verts[v])
        return np.array(pts)

    def face_normal(self, fi):
        f = self.faces[fi]
        # planenum is the face's own plane, facing the way it is drawn (VBSP writes the odd
        # plane of a pair for a face facing the negative way; side only repeats planenum & 1)
        return np.array(self.planes[f[0]][:3], dtype=np.float64)

    def point_leaf(self, p):
        node = self.models[0][9]
        while node >= 0:
            planenum, c0, c1 = self.nodes[node]
            pl = self.planes[planenum]
            node = c0 if pl[0] * p[0] + pl[1] * p[1] + pl[2] * p[2] - pl[3] >= 0 else c1
        return -1 - node

    def segment_in_solid(self, p, q):
        """True when any part of segment p-q lies in a solid leaf."""
        stack = [(self.models[0][9], p, q)]
        while stack:
            node, a, b = stack.pop()
            if node < 0:
                if self.leafs[-1 - node][0] & CONTENTS_SOLID:
                    return True
                continue
            planenum, c0, c1 = self.nodes[node]
            pl = self.planes[planenum]
            da = pl[0] * a[0] + pl[1] * a[1] + pl[2] * a[2] - pl[3]
            db = pl[0] * b[0] + pl[1] * b[1] + pl[2] * b[2] - pl[3]
            if da >= 0 and db >= 0:
                stack.append((c0, a, b))
            elif da < 0 and db < 0:
                stack.append((c1, a, b))
            else:
                t = da / (da - db)
                m = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t)
                if da >= 0:
                    stack.append((c0, a, m))
                    stack.append((c1, m, b))
                else:
                    stack.append((c1, a, m))
                    stack.append((c0, m, b))
        return False

    def in_solid_brush(self, leaf, p):
        flb, nlb = self.leafs[leaf][4], self.leafs[leaf][5]
        for k in range(nlb):
            bi = self.leafbrushes[flb + k]
            first, num, contents = self.brushes[bi]
            if not contents & CONTENTS_SOLID:
                continue
            inside = True
            for s in range(first, first + num):
                pl = self.planes[self.brushsides[s][0]]
                if pl[0] * p[0] + pl[1] * p[1] + pl[2] * p[2] - pl[3] > 0:
                    inside = False
                    break
            if inside:
                return True
        return False

    def disp_triangles(self, fi):
        """(tris [k,3,3], front normals [k,3]) of displacement face fi."""
        f = self.faces[fi]
        start, (vstart, _tstart, power) = self.dispinfo[f[6]]
        pts = self.face_points(fi)
        if len(pts) != 4:
            return np.zeros((0, 3, 3)), np.zeros((0, 3))
        sp = np.array(start)
        s = int(np.argmin(((pts - sp) ** 2).sum(axis=1)))
        c = [pts[(k + s) % 4] for k in range(4)]
        n = (1 << power) + 1
        dv = self.dispverts[vstart:vstart + n * n]
        flat = np.zeros((n * n, 3))
        for i in range(n):
            fi_ = i / (n - 1)
            e0 = c[0] + (c[1] - c[0]) * fi_
            e1 = c[3] + (c[2] - c[3]) * fi_
            for j in range(n):
                flat[i * n + j] = e0 + (e1 - e0) * (j / (n - 1))
        pos = flat + dv[:, :3] * dv[:, 3:4]
        idx = []
        for iv in range(n - 1):
            for iu in range(n - 1):
                ndx = iv * n + iu
                if ndx % 2 == 1:   # BuildTriTLtoBR
                    idx += [(ndx, ndx + n, ndx + 1), (ndx + 1, ndx + n, ndx + n + 1)]
                else:              # BuildTriBLtoTR
                    idx += [(ndx, ndx + n, ndx + n + 1), (ndx, ndx + n + 1, ndx + 1)]
        idx = np.array(idx)
        tris = pos[idx]
        ftris = flat[idx]
        base_n = self.face_normal(fi)
        nrm = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
        fn = np.cross(ftris[:, 1] - ftris[:, 0], ftris[:, 2] - ftris[:, 0])
        # the winding's front is the side the flat triangle's winding gives the base normal
        flip = (fn @ base_n) < 0
        nrm[flip] *= -1
        return tris, nrm


def pvs_rows(lump):
    if not lump:
        return []
    n = struct.unpack_from("<I", lump, 0)[0]
    row_bytes = (n + 7) // 8
    rows = []
    for i in range(n):
        ofs = struct.unpack_from("<i", lump, 4 + i * 8)[0]
        out = bytearray(row_bytes)
        o = 0
        while o < row_bytes:
            v = lump[ofs]
            if v == 0:
                o += lump[ofs + 1]
                ofs += 2
            else:
                out[o] = v
                o += 1
                ofs += 1
        rows.append(int.from_bytes(out, "little") & ((1 << n) - 1))
    return rows


def removed_pairs(base, occ):
    out = set()
    for i, (ra, rb) in enumerate(zip(base, occ)):
        d = ra & ~rb
        while d:
            j = (d & -d).bit_length() - 1
            d &= d - 1
            out.add((min(i, j), max(i, j)))
    return sorted(out)


def read_prt(path):
    portals = []
    with open(path) as f:
        lines = [l for l in f.read().splitlines() if l.strip()]
    for line in lines[3:]:
        head, _, rest = line.partition("(")
        parts = head.split()
        c0, c1 = int(parts[1]), int(parts[2])
        pts = []
        for t in ("(" + rest).split(")"):
            t = t.strip().lstrip("(")
            if t:
                pts.append([float(v) for v in t.split()])
        portals.append((c0, c1, np.array(pts)))
    return portals


def build_occluders(bsp, listpath):
    tris, nrms, two = [], [], []
    with open(listpath) as f:
        for line in f:
            w = line.split()
            if not w or w[0].startswith("#"):
                continue
            fi = int(w[1])
            if w[0] == "face":
                pts = bsp.face_points(fi)
                n = bsp.face_normal(fi)
                for k in range(1, len(pts) - 1):
                    tris.append([pts[0], pts[k], pts[k + 1]])
                    nrms.append(n)
                    two.append(w[2] == "2")
            elif w[0] == "disp":
                t, n = bsp.disp_triangles(fi)
                for k in range(len(t)):
                    tris.append(t[k])
                    nrms.append(n[k])
                    two.append(False)
    if not tris:
        return np.zeros((0, 3, 3)), np.zeros((0, 3)), np.zeros(0, dtype=bool)
    return np.array(tris), np.array(nrms), np.array(two)


def segments_blocked_by_tris(P, Q, tris, nrms, two):
    """bool [m]: segment k (P[k] -> Q[k]) crosses a triangle from its front (or a two-sided one)."""
    m = len(P)
    hit = np.zeros(m, dtype=bool)
    if len(tris) == 0:
        return hit
    v0 = tris[:, 0]
    e1 = tris[:, 1] - v0
    e2 = tris[:, 2] - v0
    D = Q - P
    for s in range(0, m, 64):
        d = D[s:s + 64, None, :]                        # [b,1,3]
        o = P[s:s + 64, None, :]
        pv = np.cross(d, e2[None])                      # [b,t,3]
        det = (pv * e1[None]).sum(-1)
        ok = np.abs(det) > 1e-12
        inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
        tv = o - v0[None]
        u = (tv * pv).sum(-1) * inv
        qv = np.cross(tv, e1[None])
        v = (d * qv).sum(-1) * inv
        t = (e2[None] * qv).sum(-1) * inv
        inside = ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-9) & (t < 1 - 1e-9)
        front = ((d * nrms[None]).sum(-1) < 0) | two[None]
        hit[s:s + 64] = (inside & front).any(axis=1)
    return hit


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--base", required=True)
    ap.add_argument("--occ", required=True)
    ap.add_argument("--occluders", required=True)
    ap.add_argument("--prt")
    ap.add_argument("--samples", type=int, default=24)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--max-pairs", type=int, default=0)
    ap.add_argument("--shard", default="", help="K/N: check only every N-th removed pair from the K-th "
                    "(0-based), to run N copies side by side; the N runs together check every pair")
    ap.add_argument("--json")
    args = ap.parse_args()

    try:
        base = Bsp(args.base)
        occ = Bsp(args.occ)
    except (OSError, ValueError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    prt = args.prt or os.path.splitext(args.occ)[0] + ".prt"
    rows_b, rows_o = pvs_rows(base.vis_lump()), pvs_rows(occ.vis_lump())
    if len(rows_b) != len(rows_o) or not rows_b:
        print("error: the two BSPs have different or no visibility data", file=sys.stderr)
        return 2
    pairs = removed_pairs(rows_b, rows_o)
    gained = removed_pairs(rows_o, rows_b)
    total = len(pairs)
    if args.max_pairs and total > args.max_pairs:
        step = total / args.max_pairs
        pairs = [pairs[int(k * step)] for k in range(args.max_pairs)]
    if args.shard:
        k, n = (int(x) for x in args.shard.split("/"))
        pairs = pairs[k::n]
    print(f"{len(rows_b)} clusters; {total} pairs removed by -occluders, {len(gained)} gained; "
          f"checking {len(pairs)}")

    tris, nrms, two = build_occluders(occ, args.occluders)
    print(f"{len(tris)} occluder triangles ({int(two.sum())} two-sided)")
    tri_lo = tris.min(axis=1) if len(tris) else np.zeros((0, 3))
    tri_hi = tris.max(axis=1) if len(tris) else np.zeros((0, 3))

    leaves_of = {}
    for li, lf in enumerate(occ.leafs):
        if lf[1] >= 0 and not lf[0] & CONTENTS_SOLID:
            leaves_of.setdefault(lf[1], []).append(li)
    portals_of = {}
    for c0, c1, pts in read_prt(prt):
        portals_of.setdefault(c0, []).append(pts)
        portals_of.setdefault(c1, []).append(pts)

    rng = random.Random(args.seed)
    sample_cache = {}
    solid_clusters = set()

    def drawn_faces(c):
        out = []
        for li in leaves_of.get(c, []):
            flf, nlf = occ.leafs[li][6], occ.leafs[li][7]
            for k in range(nlf):
                fi = occ.leaffaces[flf + k]
                ti = occ.faces[fi][5]
                if 0 <= ti < len(occ.texflags) and occ.texflags[ti] & SURF_NOT_DRAWN:
                    continue
                out.append(fi)
        return sorted(set(out))

    def empty_point(q):
        li = occ.point_leaf(q)
        return not occ.leafs[li][0] & CONTENTS_SOLID and not occ.in_solid_brush(li, q)

    def samples(c):
        """Up to --samples points for cluster c, in thirds: inside its leaves (not in a solid brush),
        on its portals (a quarter unit inside), and just in front of the faces drawn in its leaves
        (what the cluster shows; for a cluster that a detail brush fills, the only thing it has).
        A third that finds nothing leaves its share to the others."""
        if c in sample_cache:
            return sample_cache[c]
        leaves = leaves_of.get(c, [])
        vols = []
        for li in leaves:
            mins, maxs = occ.leafs[li][2], occ.leafs[li][3]
            vols.append(max(1.0, float(np.prod([maxs[k] - mins[k] for k in range(3)]))))
        polys = portals_of.get(c, [])
        faces = drawn_faces(c)
        face_pts = {fi: occ.face_points(fi) for fi in faces}

        def tri_point(pts):
            k = rng.randrange(1, len(pts) - 1)
            a, b = rng.random(), rng.random()
            if a + b > 1:
                a, b = 1 - a, 1 - b
            return pts[0] + (pts[k] - pts[0]) * a + (pts[k + 1] - pts[0]) * b

        def from_volume():
            li = rng.choices(leaves, weights=vols)[0]
            mins, maxs = occ.leafs[li][2], occ.leafs[li][3]
            p = tuple(rng.uniform(mins[k], maxs[k]) for k in range(3))
            if occ.point_leaf(p) != li or occ.in_solid_brush(li, p):
                return None
            return p

        def from_portal():
            pts = polys[rng.randrange(len(polys))]
            n = np.cross(pts[1] - pts[0], pts[2] - pts[0])
            ln = np.linalg.norm(n)
            if ln < 1e-9:
                return None
            n /= ln
            p = tri_point(pts)
            for sgn in (1, -1):
                q = tuple(p + n * 0.25 * sgn)
                li = occ.point_leaf(q)
                if occ.leafs[li][1] == c and empty_point(q):
                    return q
            return None

        def from_face():
            fi = faces[rng.randrange(len(faces))]
            pts = face_pts[fi]
            if len(pts) < 3:
                return None
            # the point of the face must be in this cluster (a detail face is listed whole in every
            # leaf it touches, so most of it may lie in other clusters): a quarter unit behind it is
            # in one of the cluster's leaves; the traced point is a quarter unit in front, in air
            p = tri_point(pts)
            n = occ.face_normal(fi)
            if occ.leafs[occ.point_leaf(tuple(p - n * 0.25))][1] != c:
                return None
            q = tuple(p + n * 0.25)
            return q if empty_point(q) else None

        sources = [g for g, ok in ((from_volume, leaves), (from_portal, polys), (from_face, faces)) if ok]
        out = []
        for idx, gen in enumerate(sources):
            want = (args.samples - len(out)) // (len(sources) - idx)
            got, tries = 0, 0
            while got < want and tries < want * 200:
                tries += 1
                q = gen()
                if q is not None:
                    out.append(q)
                    got += 1
        if not out:
            out = grid_points(c, leaves, polys, faces, face_pts)
        sample_cache[c] = out
        return out

    def grid_points(c, leaves, polys, faces, face_pts):
        """The random draws found nothing: try a fixed grid (8^3 per leaf box, 12x12 per portal side
        and per face). Points it finds are used; when it finds none, the cluster is solid (no air in
        it, and no part of a face drawn in it has air in front): nothing is seen from it or of it."""
        out = []
        g = [(k + 0.5) / 8 for k in range(8)]
        for li in leaves:
            mins, maxs = occ.leafs[li][2], occ.leafs[li][3]
            for fx in g:
                for fy in g:
                    for fz in g:
                        p = (mins[0] + (maxs[0] - mins[0]) * fx, mins[1] + (maxs[1] - mins[1]) * fy,
                             mins[2] + (maxs[2] - mins[2]) * fz)
                        if occ.point_leaf(p) == li and not occ.in_solid_brush(li, p):
                            out.append(p)
        bary = [(i / 12, j / 12) for i in range(13) for j in range(13 - i)]
        for kind, polys_ in (("portal", polys), ("face", [face_pts[fi] for fi in faces])):
            for k, pts in enumerate(polys_):
                if len(pts) < 3:
                    continue
                n = np.cross(pts[1] - pts[0], pts[2] - pts[0]) if kind == "portal" else occ.face_normal(faces[k])
                ln = np.linalg.norm(n)
                if ln < 1e-9:
                    continue
                n = n / ln
                for t in range(1, len(pts) - 1):
                    for a, b2 in bary:
                        p = pts[0] + (pts[t] - pts[0]) * a + (pts[t + 1] - pts[0]) * b2
                        for sgn in ((1, -1) if kind == "portal" else (1,)):
                            q = tuple(p + n * 0.25 * sgn)
                            inside = occ.leafs[occ.point_leaf(q)][1] == c if kind == "portal" else                                 occ.leafs[occ.point_leaf(tuple(p - n * 0.25))][1] == c
                            if inside and empty_point(q):
                                out.append(q)
        if len(out) > args.samples:
            out = [out[int(k * len(out) / args.samples)] for k in range(args.samples)]
        if not out:
            solid_clusters.add(c)
        return out

    wrong, unchecked, solid_pairs = [], [], []
    checked_segments = 0
    for (a, b) in pairs:
        A, B = samples(a), samples(b)
        if (not A and a in solid_clusters) or (not B and b in solid_clusters):
            solid_pairs.append([a, b])
            continue
        if not A or not B:
            print(f"  UNCHECKED {a}<->{b}: no sample point in {'both' if not A and not B else (a if not A else b)}")
            unchecked.append([a, b])
            continue
        P = np.array([p for p in A for _ in B])
        Q = np.array([q for _ in A for q in B])
        checked_segments += len(P)
        lo = np.minimum(P.min(axis=0), Q.min(axis=0)) - 1
        hi = np.maximum(P.max(axis=0), Q.max(axis=0)) + 1
        sel = np.all((tri_hi >= lo) & (tri_lo <= hi), axis=1) if len(tris) else np.zeros(0, dtype=bool)
        blocked = segments_blocked_by_tris(P, Q, tris[sel], nrms[sel], two[sel])
        clear = None
        for k in np.nonzero(~blocked)[0]:
            if not occ.segment_in_solid(tuple(P[k]), tuple(Q[k])):
                clear = k
                break
        if clear is not None:
            wrong.append({"pair": [a, b], "from": list(map(float, P[clear])), "to": list(map(float, Q[clear]))})
            print(f"  WRONGLY REMOVED {a}<->{b}: clear segment "
                  f"({P[clear][0]:.2f} {P[clear][1]:.2f} {P[clear][2]:.2f}) -> "
                  f"({Q[clear][0]:.2f} {Q[clear][1]:.2f} {Q[clear][2]:.2f})")
    print(f"{len(pairs)} pairs, {checked_segments} segments traced: {len(wrong)} wrongly removed, "
          f"{len(unchecked)} unchecked, {len(solid_pairs)} with a solid cluster (nothing to see)")
    if args.json:
        with open(args.json, "w") as f:
            json.dump({"clusters": len(rows_b), "removed": total, "gained": len(gained),
                       "checked": len(pairs), "segments": checked_segments, "wrong": wrong,
                       "unchecked": unchecked, "solid_cluster_pairs": solid_pairs}, f, indent=1)
    return 2 if wrong or unchecked else 0


if __name__ == "__main__":
    sys.exit(main())
