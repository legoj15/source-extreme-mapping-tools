#!/usr/bin/env python3
r"""Geometry statistics behind the design limits of vvis -occluders (docs/vvis_occluders.md), per BSP.

  python -I .agents/scripts/vvis_occluder_stats.py faces   --bsp MAP.bsp --game DIR
  python -I .agents/scripts/vvis_occluder_stats.py disps   --bsp MAP.bsp --game DIR
  python -I .agents/scripts/vvis_occluder_stats.py brushes --bsp MAP.bsp --game DIR [--prt MAP.prt]

  faces    how far the vertices of the opaque drawn planar world faces are from the plane they name: how many
           lie within each cap, how many after centring the slab (what EPS_SLAB_MAX has to cover; #192 item 4)
  disps    the opaque displacements: how many move sideways of their base normal, and how many are still a
           heightfield (every grid cell strictly convex and turning the flat way) when projected along the
           base normal, the world up, the mean triangle normal or the mean offset vector (#192 item 1)
  brushes  the solid detail brushes whose every non-bevel side has an opaque material, and with --prt how many
           portals lie wholly inside one (0.1 margin) or have a vertex inside one: the most a "detail volume
           is solid" rule (#192 item 3) could ever act on

Uses vvis_occluder_check's BSP reader and its own material table, so "opaque" means what the soundness check
means.  Needs numpy.
"""
import argparse
import sys
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parent)]       # python -I drops the script's folder
import numpy as np  # noqa: E402

import vvis_occluder_check as ck  # noqa: E402


def world_faces(b, mats, planar=True):
    """Yield (face index) of opaque world-model faces that some non-solid leaf lists (planar) or that are
    displacements (planar False)."""
    in_leaf = set()
    for lf in b.leafs:
        if lf[1] >= 0 and not lf[0] & ck.CONTENTS_SOLID:
            in_leaf.update(b.leaffaces[lf[6]:lf[6] + lf[7]])
    m0 = b.models[0]
    for fi in range(m0[10], m0[10] + m0[11]):
        f = b.faces[fi]
        if (f[6] < 0) != planar or f[4] < 3 or (planar and fi not in in_leaf):
            continue
        name, flags = b.face_material(fi)
        kind, _ = mats.classify(name, flags)
        if kind is not None:
            yield fi


def cmd_faces(b, mats, args):
    devs = []
    for fi in world_faces(b, mats):
        pts = b.face_points(fi)
        pl = b.planes[b.faces[fi][0]]
        d = pts @ np.array(pl[:3]) - pl[3]
        devs.append((d.min(), d.max()))
    a = np.array(devs)
    far = np.maximum(np.abs(a[:, 0]), np.abs(a[:, 1]))
    half = (a[:, 1] - a[:, 0]) / 2
    print(f"{len(a)} opaque drawn planar faces; farthest vertex {far.max():.4f}, thickest centred slab "
          f"half-width {half.max():.4f}")
    for cap in (0.004, 0.01, 0.05, 0.1, 0.25, 0.5, 1.0):
        print(f"  within {cap:<5}: {(far <= cap).sum():7d} faces by distance from the named plane, "
              f"{(half <= cap).sum():7d} by half-width of the centred slab")
    return 0


def _grid(b, fi):
    f = b.faces[fi]
    start, (vstart, _t, power) = b.dispinfo[f[6]]
    pts = b.face_points(fi)
    if len(pts) != 4:
        return None
    s = int(np.argmin(((pts - np.array(start)) ** 2).sum(axis=1)))
    c = [pts[(k + s) % 4] for k in range(4)]
    n = (1 << power) + 1
    dv = b.dispverts[vstart:vstart + n * n]
    flat = np.zeros((n * n, 3))
    for i in range(n):
        e0 = c[0] + (c[1] - c[0]) * (i / (n - 1))
        e1 = c[3] + (c[2] - c[3]) * (i / (n - 1))
        for j in range(n):
            flat[i * n + j] = e0 + (e1 - e0) * (j / (n - 1))
    return n, flat.reshape(n, n, 3), (flat + dv[:, :3] * dv[:, 3:4]).reshape(n, n, 3), dv


def _cells_ok(flat, pos, d):
    """Every cell strictly convex and turning the way the flat cell does, seen along d."""
    a = np.cross(d, [1, 0, 0]) if abs(d[0]) < 0.9 else np.cross(d, [0, 1, 0])
    u = a / np.linalg.norm(a)
    v = np.cross(d, u)

    def turns(q):
        P = np.stack([q @ u, q @ v], axis=-1)
        c = [P[:-1, :-1], P[1:, :-1], P[1:, 1:], P[:-1, 1:]]
        out = []
        for k in range(4):
            e1, e2 = c[(k + 1) % 4] - c[k], c[(k + 2) % 4] - c[(k + 1) % 4]
            out.append(e1[..., 0] * e2[..., 1] - e1[..., 1] * e2[..., 0])
        return np.stack(out)
    sign = np.sign(turns(flat).mean())
    return bool(np.all(turns(pos) * sign > 0.02))


def cmd_disps(b, mats, args):
    total = sideways = 0
    cats = {"base normal": 0, "world up": 0, "mean triangle normal": 0, "mean offset vector": 0, "any": 0, "none": 0}
    for fi in world_faces(b, mats, planar=False):
        g = _grid(b, fi)
        if g is None:
            continue
        total += 1
        n, flat, pos, dv = g
        bn = b.face_normal(fi)
        off = pos - flat
        lat = off - (off @ bn)[..., None] * bn
        sideways += np.linalg.norm(lat, axis=-1).max() > 0.01
        cand = {"base normal": bn}
        if bn[2] > 1e-3:
            cand["world up"] = np.array([0, 0, 1.0])
        _tris, nrm = b.disp_triangles(fi)
        mn = nrm.sum(axis=0)
        if np.linalg.norm(mn) > 0:
            cand["mean triangle normal"] = mn / np.linalg.norm(mn)
        mv = dv[:, :3].mean(axis=0)
        if np.linalg.norm(mv) > 0:
            cand["mean offset vector"] = mv / np.linalg.norm(mv)
        ok = [k for k, d in cand.items() if d @ bn > 0.05 and _cells_ok(flat, pos, d)]
        for k in ok:
            cats[k] += 1
        cats["any" if ok else "none"] += 1
    print(f"{total} opaque displacements; {sideways} move sideways of their base normal by more than 0.01")
    print("heightfield (every cell strictly convex, turning the flat way) along: "
          + ", ".join(f"{k} {v}" for k, v in cats.items()))
    return 0


def cmd_brushes(b, mats, args):
    listed = set()
    for lf in b.leafs:
        if lf[1] >= 0 and not lf[0] & ck.CONTENTS_SOLID:
            listed.update(b.leafbrushes[lf[4]:lf[4] + lf[5]])
    elig = []
    for bi in sorted(listed):
        first, num, contents = b.brushes[bi]
        if not contents & ck.CONTENTS_SOLID:
            continue
        planes, ok = [], True
        for planenum, texinfo, _disp, bevel in b.brushsides[first:first + num]:
            if bevel:
                continue
            if not 0 <= texinfo < len(b.texflags) or mats.classify(
                    b.texnames[b.texdata_of[texinfo]], b.texflags[texinfo])[0] is None:
                ok = False
                break
            planes.append(b.planes[planenum])
        if ok and len(planes) >= 4:
            elig.append((np.array([p[:3] for p in planes]), np.array([p[3] for p in planes])))
    print(f"{len(listed)} brushes listed in non-solid leaves; {len(elig)} solid ones with an opaque material on "
          f"every non-bevel side")
    if args.prt:
        portals = ck.read_prt(args.prt)
        inside = touching = 0
        for _c0, _c1, pts in portals:
            for N, D in elig:
                d = (pts @ N.T - D).max(axis=1)
                if (d < -0.1).all():
                    inside += 1
                    break
                if (d < 0).any():
                    touching += 1
                    break
        print(f"{len(portals)} portals: {inside} wholly inside such a brush (0.1 margin), {touching} more with a "
              f"vertex inside one")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["faces", "disps", "brushes"])
    ap.add_argument("--bsp", required=True)
    ap.add_argument("--game", required=True, help="the game folder (gameinfo.txt), for the VMTs")
    ap.add_argument("--prt", help="portal file (brushes)")
    args = ap.parse_args(argv)
    b = ck.Bsp(args.bsp)
    mats = ck.Materials(b.pak, args.game)
    return {"faces": cmd_faces, "disps": cmd_disps, "brushes": cmd_brushes}[args.what](b, mats, args)


if __name__ == "__main__":
    sys.exit(main())
