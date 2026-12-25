#!/usr/bin/env python3
r"""Check that vvis -occluders removed no cluster pair a straight line connects.

Shares no code and no choice with vvis: for every cluster pair the occluder run drops
(visible in the base BSP, not in the occluder BSP), it samples points in the two clusters
and traces the segments between them against what a player's view is stopped by, decided
here from the BSP and the materials, not from vvis's choice. What it does share with vvis
is the engine's published construction of a displacement (public/builddisp.cpp), which
both read from the same source and write apart (vvis in C++ float, this script in numpy
float32), so an error in one is not an error in the other:
  * structural solid: the segment enters a solid leaf of the BSP tree;
  * the world model's drawn faces that this script's own material table calls
    opaque (texinfo flags, then the VMT read from the map's pak and the game's
    search paths, a patch through its include). A planar face blocks a segment
    that crosses it from its front, or from either side when its material has
    $nocull. A planar face wound the other way than the engine draws front faces
    (not clockwise seen from the front, by its fan from its first vertex) blocks
    nothing: which side the engine draws it on is not known. Every displacement face
    with an opaque material blocks as its full-power triangle grid (the vertices in
    float32 as CCoreDispInfo::GenerateDispSurf computes them, and its diagonals),
    from the front only, whether or not vvis used it as a heightfield. A triangle's
    front is the side its base face's plane normal points to: each triangle is
    oriented so that its flat counterpart (the same grid indices on the base
    quad) faces along the base plane's normal. Back faces never block.
A segment is blocked only when it is blocked going each way (from A to B and from
B to A, as two players see), or runs through solid: a segment one player sees
along keeps the pair. One clear segment: the pair was wrongly removed.

The dump vvis -occluderdump wrote is only compared with this script's choice:
every face or displacement vvis uses that this script calls see-through, and
every face vvis treats as two-sided that this script calls one-sided, is printed
and fails the check. Opaque faces vvis did not use are counted (they block here
all the same: the engine draws them).

Samples per cluster, in thirds: at random inside its leaves (not inside a solid
brush of the leaf, so not inside a detail brush); on its portals from the .prt
(nudged a quarter unit into the cluster), which is where the extreme sight lines
of a portal chain run; and a quarter unit in front of the parts of the faces
drawn in its leaves that lie in the cluster (the point a quarter unit behind the
face and the point a quarter unit in front both in the cluster). When the random
draws find no point in a cluster, a fixed grid over its leaf boxes, portals and
faces is tried; a cluster where that finds none is solid (a detail brush fills
it, and no part of a face drawn in it has air in front: nothing is seen from it
or of it), and its pairs are counted apart, not as failures. A pair left without
points any other way is printed as unchecked and makes the exit code 2: an
unchecked pair is not a pass. A pass means no clear segment among the
samples^2 traced per pair; it is a sampled check, not a proof.

Usage:
  python -I .agents/scripts/vvis_occluder_check.py --base BASE.bsp --occ OCC.bsp \
      --occluders LIST.txt --game GAMEDIR [--prt MAP.prt] [--samples 24] [--seed 1] \
      [--max-pairs N] [--shard K/N] [--json OUT.json]
  python -I .agents/scripts/vvis_occluder_check.py --base DEFAULT.bsp --occ MERGE.bsp \
      --game GAMEDIR [--structure-only] [--samples 64] ...

  --base       the map vis'd without -occluders
  --occ        the same map vis'd with -occluders (its geometry is used)
  --occluders  the file vvis -occluderdump wrote on the --occ run (compared only);
               without it nothing is compared, so any two vis runs of one map can be
               checked: the pairs --occ drops that --base keeps (#189: --base
               -nomergeflow, --occ the default flow)
  --structure-only  trace against solid leaves only, no face blocks: what a portal
               flow (which knows nothing of detail) must keep. A clear segment then
               means the flow is unsound even where a drawn face happens to hide it
  --game       the game folder vvis ran with (its gameinfo.txt search paths)
  --prt        portal file (default: OCC.bsp with .prt)
  --samples    points per cluster (default 24; segments per pair = samples^2)
  --max-pairs  check at most N removed pairs, spread evenly (default: all)
  --shard      K/N: only every N-th pair from the K-th, for N runs side by side

Exit code: 0 every removed pair checked, no clear segment found and no face vvis
used that this script calls see-through; 2 otherwise (each wrongly removed pair is
printed with a clear segment, each disagreement with the face and the reason), or
a usage or read error. Pairs the occluder run gained are counted, not judged: a
gain is never a hole, and the default flow can gain (a window the occluders drop changes
which windows are merged further on). Needs numpy.
"""
import argparse
import io
import json
import os
import random
import re
import struct
import sys
import zipfile
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parents[2] / 'game' / 'bin' / 'x64' / 'scripts' / p) for p in ('lib', '.')]  # python -I drops the script's folder
import numpy as np  # noqa: E402

import gameinfo_search  # noqa: E402

CONTENTS_SOLID = 1
L_PLANES, L_TEXDATA, L_VERTS, L_VIS, L_NODES, L_TEXINFO, L_FACES, L_LEAFS = 1, 2, 3, 4, 5, 6, 7, 10
L_EDGES, L_SURFEDGES, L_MODELS, L_LEAFFACES, L_LEAFBRUSHES, L_BRUSHES, L_BRUSHSIDES = 12, 13, 14, 16, 17, 18, 19
L_DISPINFO, L_DISPVERTS, L_PAKFILE, L_TEXSTRDATA, L_TEXSTRTABLE = 26, 33, 40, 43, 44
# public/bspflags.h: SURF_SKY2D 0x2, SKY 0x4, WARP 0x8, TRANS 0x10, TRIGGER 0x40, NODRAW 0x80,
# HINT 0x100, SKIP 0x200 (0x400 is NOLIGHT, which is drawn)
SURF_NOT_DRAWN = 0x4 | 0x80 | 0x100 | 0x200 | 0x2   # sky, nodraw, hint, skip, sky2d (sampling only)

# ---------------------------------------------------------------------------
# This script's own material table. Written apart from vvis's (occluders.cpp
# s_MatRules) on purpose: the check is only as good as its independence.
# A face is opaque here only when every one of these says nothing against it.

# texinfo flags that mean "not an opaque drawn surface": sky2d, sky, warp
# (water), trans, trigger, nodraw, hint, skip
TEXINFO_SEE_THROUGH = {0x2: "sky2d", 0x4: "sky", 0x8: "warp", 0x10: "trans", 0x40: "trigger",
                       0x80: "nodraw", 0x100: "hint", 0x200: "skip"}
# VMT keys that, set to a non-zero value anywhere in the material (any block, a
# patch's include, insert and replace), make it see-through or not drawn
VMT_SEE_THROUGH_KEYS = {
    "$translucent", "$alphatest", "$additive", "$vertexalpha", "$distancealpha", "$decal",
    "$depthblend", "$softedges", "$no_draw",
    "%compilenodraw", "%compilewater", "%compileslime", "%compilefog", "%compilesky", "%compile2dsky",
    "%compiletrigger", "%compileclip", "%compileplayerclip", "%compilenpcclip", "%compilehint",
    "%compileskip", "%compileinvisible", "%compileorigin", "%compileareaportal", "%compileoccluder",
    "%compileblocklight",
}
# shaders that draw an opaque surface (after dropping SDK_ and a _DX9-style suffix)
OPAQUE_SHADERS = {"lightmappedgeneric", "worldvertextransition", "lightmapped_4wayblend",
                  "worldtwotextureblend", "unlitgeneric", "vertexlitgeneric"}
SHADER_SUFFIXES = ("_hdr_dx9", "_dx9", "_dx8", "_dx6")

# Every see-through rule has a name, so the checker can be mutated (--disable-rule) and its tests
# shown to fail without the rule: a rule that no fixture needs is a rule nothing checks. The names:
# "texinfo:<flag>" per TEXINFO_SEE_THROUGH, each key of VMT_SEE_THROUGH_KEYS, and the rest below.
OTHER_RULES = (
    "$alpha",                    # $alpha below 1
    "proxy-key",                 # a Proxies key or block whose name contains "alpha"
    "proxy-value:alpha",         # a Proxies value that contains "alpha"
    "proxy-value:$translucent",  # a Proxies value that contains "$translucent"
    "nested-blocks",             # keys in a block below the shader's own (conditional, fallback, insert)
    "patch-include",             # a patch's include is read (else the material is missing)
    "include-keys",              # the keys of a patch's include count
    "shader",                    # the shader is one of OPAQUE_SHADERS
    "missing",                   # a material that cannot be read is see-through
)
RULE_NAMES = (["texinfo:" + n for n in TEXINFO_SEE_THROUGH.values()] + sorted(VMT_SEE_THROUGH_KEYS)
              + list(OTHER_RULES))


def vmt_path(name):
    """The file of a material name or a patch's include: slashes made '/', leading slashes, an
    optional "materials/" and a trailing ".vmt" (case ignored) dropped, then "materials/" and
    ".vmt" put back. vvis does the same (occluders.cpp VmtPath)."""
    s = name.replace("\\", "/").lstrip("/")
    if s.lower().startswith("materials/"):
        s = s[10:]
    if s.lower().endswith(".vmt"):
        s = s[:-4]
    return f"materials/{s}.vmt"


_CLEAN_NUMBER = re.compile(r"[ \t]*[+-]?(?:[0-9]+\.?[0-9]*|\.[0-9]+)(?:[eE][+-]?[0-9]+)?[ \t]*")


def clean_number(v):
    """The value as a float when it is a clean number ([+-] digits [. digits] [e[+-]digits], nothing
    else), else None. vvis's CleanNumber is the same grammar: KeyValues::GetFloat of a string is atof,
    which reads "abc" as 0 and "0.5x" as 0.5, and what the material system makes of such a value is not
    known, so a value that is not a clean number is never trusted to mean opaque."""
    s_ = str(v)
    return float(s_.strip(" \t")) if _CLEAN_NUMBER.fullmatch(s_) else None


def flag_on(v):
    """A flag that removes occlusion: on when nonzero or not a clean number."""
    x = clean_number(v)
    return x is None or x != 0


def flag_on_strict(v):
    """$nocull, which adds occlusion: on only when a clean nonzero number."""
    x = clean_number(v)
    return x is not None and abs(x) >= 1  # whole part nonzero, as an integer read takes it


def alpha_at_least_one(v):
    x = clean_number(v)
    return x is not None and x >= 1.0


class Materials:
    """VMT lookup (the map's pak first, then the game's search paths) and the
    classification: (kind, reason) with kind None (see-through), 1 (opaque,
    front only) or 2 (opaque, both sides)."""

    def __init__(self, pak_bytes, game_dir, disabled=()):
        self.disabled = set(disabled)          # rules switched off (mutation testing only)
        self.pak = None
        if pak_bytes:
            try:
                z = zipfile.ZipFile(io.BytesIO(pak_bytes))
                self.pak = {n.lower().replace("\\", "/"): n for n in z.namelist()}
                self.zip = z
            except zipfile.BadZipFile:
                self.pak = None
        self.paths = gameinfo_search.search_paths(Path(game_dir)) if game_dir else []
        self.cache = {}

    def on(self, rule):
        return rule not in self.disabled

    def read(self, rel):
        rel = rel.lower().replace("\\", "/").lstrip("/")
        if self.pak is not None and rel in self.pak:
            try:
                return self.zip.read(self.pak[rel])
            except Exception:  # noqa: BLE001 - an unreadable entry is a missing material
                return None
        try:
            found = gameinfo_search.find_in(self.paths, rel, strict=False)
            return found.read_bytes() if found else None
        except OSError:
            return None

    def _load(self, name, depth, facts):
        data = self.read(vmt_path(name))
        if data is None:
            return False
        # a byte-order mark is kept: vvis reads the VMT with KeyValues, which does not skip one,
        # so the shader name does not match and the material is not an occluder there either
        text = data.decode("utf-8", errors="replace")
        kv = gameinfo_search.parse_keyvalues(text)
        root = next(((k, v) for k, v in kv if isinstance(v, list)), None)
        if root is None:
            return False
        shader, items = root[0].lower(), root[1]
        if shader == "patch":
            inc = next((v for k, v in items if k.lower() == "include" and isinstance(v, str)), "")
            if not inc or depth >= 4 or not self.on("patch-include"):
                return False
            if not self._load(inc, depth + 1, facts):
                return False
        else:
            facts["shader"] = shader
        if depth == 0 or self.on("include-keys"):
            self._scan(items, facts, False)
        return True

    def _scan(self, items, facts, in_proxies):
        for k, v in items:
            kl = k.lower()
            # the proxy rule (vvis's ScanKeys applies the same one): anywhere under a Proxies
            # block, a key (a block or a value) whose name contains "alpha", or a value that
            # contains "alpha" or "$translucent" (case ignored), is a proxy that can make the
            # surface see-through at run time
            if in_proxies and "alpha" in kl and self.on("proxy-key"):
                facts["why"].append(f"proxy key {k}")
            if isinstance(v, list):
                if self.on("nested-blocks"):
                    self._scan(v, facts, in_proxies or kl == "proxies")
                continue
            vl = v.strip().lower()
            if in_proxies:
                if "alpha" in vl and self.on("proxy-value:alpha"):
                    facts["why"].append(f"a proxy value {vl}")
                elif "$translucent" in vl and self.on("proxy-value:$translucent"):
                    facts["why"].append(f"a proxy value {vl}")
                continue
            if kl in VMT_SEE_THROUGH_KEYS and flag_on(v):
                if self.on(kl):
                    facts["why"].append(kl)
            elif kl == "$alpha" and not alpha_at_least_one(v):
                if self.on("$alpha"):
                    facts["why"].append("$alpha below 1")
            elif kl == "$nocull" and flag_on_strict(v):
                facts["nocull"] = True

    def material(self, name):
        key = name.lower().replace("\\", "/")
        if key not in self.cache:
            facts = {"shader": "", "why": [], "nocull": False}
            facts["found"] = self._load(key, 0, facts)
            self.cache[key] = facts
        return self.cache[key]

    def classify(self, name, texflags):
        for bit, label in TEXINFO_SEE_THROUGH.items():
            if texflags & bit and self.on("texinfo:" + label):
                return None, f"texinfo {label}"
        f = self.material(name)
        if not f["found"] and self.on("missing"):
            return None, "material missing or unreadable"
        if f["why"]:
            return None, ", ".join(sorted(set(f["why"])))
        sh = f["shader"]
        if sh.startswith("sdk_"):
            sh = sh[4:]
        for suf in SHADER_SUFFIXES:
            if sh.endswith(suf):
                sh = sh[:-len(suf)]
                break
        if sh not in OPAQUE_SHADERS and self.on("shader"):
            return None, f"shader {f['shader'] or '?'} not known to be opaque"
        return (2, "opaque, $nocull") if f["nocull"] else (1, "opaque")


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
        self.texdata_of = [struct.unpack_from("<i", d, o + 68)[0] for o in self._recs(L_TEXINFO, 72)]
        so, sl, _ = self._lump(L_TEXSTRDATA)
        strdata = d[so:so + sl]
        to, tl, _ = self._lump(L_TEXSTRTABLE)
        table = struct.unpack_from(f"<{tl // 4}i", d, to)
        self.texnames = []
        for o in self._recs(L_TEXDATA, 32):
            sid = struct.unpack_from("<i", d, o + 12)[0]
            ofs = table[sid] if 0 <= sid < len(table) else -1
            end = strdata.find(b"\0", ofs) if ofs >= 0 else -1
            self.texnames.append(strdata[ofs:end].decode("latin-1") if end >= 0 else "")
        po, pl, _ = self._lump(L_PAKFILE)
        self.pak = d[po:po + pl]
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

    def face_material(self, fi):
        """(material name, texinfo flags) of face fi."""
        ti = self.faces[fi][5]
        if not 0 <= ti < len(self.texflags):
            return "", 0
        td = self.texdata_of[ti]
        return (self.texnames[td] if 0 <= td < len(self.texnames) else ""), self.texflags[ti]

    def disp_triangles(self, fi):
        """(tris [k,3,3], front normals [k,3]) of displacement face fi: its full-power grid, the
        vertices in float32 operation for operation as CCoreDispInfo::GenerateDispSurf computes them
        (public/builddisp.cpp), split the way CCoreDispInfo does. A triangle's front normal is its own (displaced) normal, turned
        so that the same triangle on the flat base quad faces along the base face's plane normal:
        the index lists below wind either way round, the base plane says which side is drawn."""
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
        f32 = np.float32
        p = [np.asarray(x, dtype=f32) for x in c]           # the face's float32 vertices, from the start corner
        oo = f32(1.0) / f32(n - 1)
        edge0 = (p[1] - p[0]) * oo
        edge1 = (p[2] - p[3]) * oo
        flat32 = np.zeros((n, n, 3), dtype=f32)
        for i in range(n):
            end0 = edge0 * f32(i) + p[0]
            end1 = edge1 * f32(i) + p[3]
            step = (end1 - end0) * oo
            for j in range(n):
                flat32[i, j] = end0 + step * f32(j)
        flat32 = flat32.reshape(n * n, 3)
        pos32 = flat32 + dv[:, :3].astype(f32) * dv[:, 3:4].astype(f32)
        flat = flat32.astype(np.float64)
        pos = pos32.astype(np.float64)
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
        # orient each triangle by its flat counterpart against the base plane's normal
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


def read_dump(listpath):
    """vvis -occluderdump: {face: 1|2} planar faces and the set of displacement faces it used."""
    faces, disps = {}, set()
    with open(listpath) as f:
        for line in f:
            w = line.split()
            if not w or w[0].startswith("#"):
                continue
            if w[0] == "face":
                faces[int(w[1])] = int(w[2])
            elif w[0] == "disp":
                disps.add(int(w[1]))
    return faces, disps


def fan_clockwise(pts, n):
    """Every fan triangle (from the first vertex) turns clockwise seen from the front, against the plane
    normal n, the winding VBSP gives front faces and the engine culls by; a zero-area triangle turns no
    way. A face wound the other way, or a mix, blocks nothing here: which side the engine draws it on
    is not known."""
    pos = neg = 0
    for k in range(1, len(pts) - 1):
        t = float(np.dot(np.cross(pts[k] - pts[0], pts[k + 1] - pts[0]), n))
        pos += t > 0
        neg += t < 0
    return pos == 0 and neg > 0


def build_occluders(bsp, mats):
    """This script's occluders over the world model's faces: (tris, front normals, two-sided
    flags, {face: (kind, reason, material)}). A planar face counts only when some leaf with a
    cluster that is not solid lists it (what the engine draws; vvis applies the same filter), so
    an undrawn face cannot block here and hide a clear line. Displacements are in no leaf's list
    and are all taken."""
    tris, nrms, two, verdict = [], [], [], {}
    in_leaf = set()
    for lf in bsp.leafs:
        if lf[1] >= 0 and not lf[0] & CONTENTS_SOLID:
            in_leaf.update(bsp.leaffaces[lf[6]:lf[6] + lf[7]])
    m0 = bsp.models[0]
    for fi in range(m0[10], min(m0[10] + m0[11], len(bsp.faces))):
        f = bsp.faces[fi]
        if f[4] < 3:
            continue
        if f[6] < 0 and fi not in in_leaf:
            continue
        name, flags = bsp.face_material(fi)
        kind, why = mats.classify(name, flags)
        verdict[fi] = (kind, why, name)
        if kind is None:
            continue
        if f[6] >= 0:                      # displacement: its triangles, front only
            t, n = bsp.disp_triangles(fi)
            for k in range(len(t)):
                tris.append(t[k])
                nrms.append(n[k])
                two.append(False)
            continue
        pts = bsp.face_points(fi)
        n = bsp.face_normal(fi)
        if kind == 1 and not fan_clockwise(pts, n):
            verdict[fi] = (None, "wound against its plane (not clockwise seen from the front)", name)
            continue
        for k in range(1, len(pts) - 1):
            tris.append([pts[0], pts[k], pts[k + 1]])
            nrms.append(n)
            two.append(kind == 2)
    if not tris:
        return np.zeros((0, 3, 3)), np.zeros((0, 3)), np.zeros(0, dtype=bool), verdict
    return np.array(tris), np.array(nrms), np.array(two), verdict


def compare_with_dump(bsp, verdict, dump_faces, dump_disps):
    """Disagreements with vvis's choice: (failures, (opaque planar faces vvis did not use, opaque
    displacements vvis did not use)). A failure is a face vvis blocks with that this script does
    not let block: see-through here, or one-sided here where vvis took both sides."""
    fails = []
    for fi, k in sorted(dump_faces.items()):
        kind, why, name = verdict.get(fi, (None, "not a world-model face", ""))
        if kind is None:
            fails.append(f"face {fi} ({name}): vvis uses it, this script calls it see-through: {why}")
        elif k == 2 and kind == 1:
            fails.append(f"face {fi} ({name}): vvis blocks from both sides, the material draws only its front")
    for fi in sorted(dump_disps):
        kind, why, name = verdict.get(fi, (None, "not a world-model face", ""))
        if kind is None:
            fails.append(f"displacement {fi} ({name}): vvis uses it, this script calls it see-through: {why}")
    planar_unused = sum(1 for fi, (kind, _w, _n) in verdict.items()
                        if kind is not None and bsp.faces[fi][6] < 0 and fi not in dump_faces)
    disp_unused = sum(1 for fi, (kind, _w, _n) in verdict.items()
                      if kind is not None and bsp.faces[fi][6] >= 0 and fi not in dump_disps)
    return fails, (planar_unused, disp_unused)


def segments_blocked_by_tris(P, Q, tris, nrms, two):
    """bool [m]: segment k is blocked both ways: going P[k] -> Q[k] it crosses a triangle from
    the triangle's front (or a two-sided one), and going Q[k] -> P[k] as well (a player at
    either end sees along the segment unless it is blocked going away from him)."""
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
        dn = (d * nrms[None]).sum(-1)
        fwd = (dn < 0) | two[None]
        back = (dn > 0) | two[None]
        hit[s:s + 64] = (inside & fwd).any(axis=1) & (inside & back).any(axis=1)
    return hit


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--base")
    ap.add_argument("--occ")
    ap.add_argument("--occluders")
    ap.add_argument("--structure-only", action="store_true")
    ap.add_argument("--game")
    ap.add_argument("--prt")
    ap.add_argument("--samples", type=int, default=24)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--max-pairs", type=int, default=0)
    ap.add_argument("--shard", default="", help="K/N: check only every N-th removed pair from the K-th "
                    "(0-based), to run N copies side by side; the N runs together check every pair")
    ap.add_argument("--json")
    ap.add_argument("--kept", action="append", default=[], metavar="A,B",
                    help="clusters A and B are a pair the occluder run keeps (visible in --occ) and that "
                    "is known to be visible: require a clear sampled segment between them (repeatable)")
    ap.add_argument("--expect-material", action="append", default=[], metavar="NAME=WHY",
                    help="the drawn faces of material NAME are called see-through for a reason that "
                    "contains WHY (or opaque, for WHY = opaque) here (repeatable)")
    ap.add_argument("--disable-rule", action="append", default=[], metavar="RULE",
                    help="mutation testing: switch one of this script's see-through rules off (repeatable; "
                    "--list-rules names them), to show that a fixture needs it")
    ap.add_argument("--list-rules", action="store_true", help="print the rule names --disable-rule takes")
    args = ap.parse_args(argv)
    if args.list_rules:
        print("\n".join(RULE_NAMES))
        return 0
    for need in ("base", "occ", "game"):
        if not getattr(args, need):
            ap.error(f"--{need} is required (every mode except --list-rules; without --game the VMTs of "
                     f"the game's search paths are not read and every material of them looks missing)")
    if args.structure_only and (args.occluders or args.kept or args.expect_material or args.disable_rule):
        ap.error("--structure-only traces no faces, so it cannot be combined with --occluders, --kept, "
                 "--expect-material or --disable-rule")
    for r in args.disable_rule:
        if r not in RULE_NAMES:
            ap.error(f"unknown rule {r!r} (--list-rules names them)")
    kept_pairs = []
    for spec in args.kept:
        try:
            ka, kb = (int(x) for x in spec.split(","))
        except ValueError:
            ap.error(f"--kept wants two cluster numbers A,B, not {spec!r}")
        kept_pairs.append((ka, kb))
    expectations = []
    for spec in args.expect_material:
        name, eq, why = spec.partition("=")
        if not eq or not name or not why:
            ap.error(f"--expect-material wants NAME=WHY, not {spec!r}")
        expectations.append((name, why))

    try:
        base = Bsp(args.base)
        occ = Bsp(args.occ)
        rows_b, rows_o = pvs_rows(base.vis_lump()), pvs_rows(occ.vis_lump())
    except (OSError, ValueError, IndexError, struct.error) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    prt = args.prt or os.path.splitext(args.occ)[0] + ".prt"
    if len(rows_b) != len(rows_o) or not rows_b:
        print("error: the two BSPs have different or no visibility data", file=sys.stderr)
        return 2
    for ka, kb in kept_pairs:
        if not (0 <= ka < len(rows_o) and 0 <= kb < len(rows_o) and ka != kb):
            ap.error(f"--kept {ka},{kb}: wants two different cluster numbers in 0..{len(rows_o) - 1}")
    kept_pairs = [(min(ka, kb), max(ka, kb)) for ka, kb in kept_pairs]
    pairs = removed_pairs(rows_b, rows_o)
    gained = removed_pairs(rows_o, rows_b)
    total = len(pairs)
    if args.max_pairs and total > args.max_pairs:
        step = total / args.max_pairs
        pairs = [pairs[int(k * step)] for k in range(args.max_pairs)]
    if args.shard:
        k, n = (int(x) for x in args.shard.split("/"))
        pairs = pairs[k::n]
    print(f"{len(rows_b)} clusters; {total} pairs removed by {'-occluders' if args.occluders else '--occ'}, "
          f"{len(gained)} gained; checking {len(pairs)}")

    if args.structure_only:
        tris, nrms, two, verdict = np.zeros((0, 3, 3)), np.zeros((0, 3)), np.zeros(0, dtype=bool), {}
        print("structure only: segments are traced against solid leaves, no face blocks")
    else:
        mats = Materials(occ.pak, args.game, args.disable_rule)
        tris, nrms, two, verdict = build_occluders(occ, mats)
        if args.disable_rule:
            print(f"MUTATED: rules switched off: {', '.join(args.disable_rule)}")
    fails, planar_unused, disp_unused = [], 0, 0
    dump_faces, dump_disps = {}, set()
    if args.occluders:
        try:
            dump_faces, dump_disps = read_dump(args.occluders)
        except (OSError, ValueError, IndexError) as e:
            print(f"error: occluder dump {args.occluders}: {e}", file=sys.stderr)
            return 2
        fails, (planar_unused, disp_unused) = compare_with_dump(occ, verdict, dump_faces, dump_disps)
    nop = sum(1 for k, _w, _n in verdict.values() if k is not None)
    print(f"{len(tris)} occluder triangles ({int(two.sum())} two-sided) from {nop} opaque world faces "
          f"of {len(verdict)}; vvis used {len(dump_faces)} faces and {len(dump_disps)} displacements")
    print(f"disagreements: {len(fails)} faces vvis uses that this script does not let block; "
          f"{planar_unused} opaque planar faces and {disp_unused} opaque displacements vvis did not use "
          f"(they block here all the same)")
    for line in fails[:40]:
        print(f"  DISAGREE {line}")
    if len(fails) > 40:
        print(f"  ... and {len(fails) - 40} more")
    expect_bad = []
    for name, why in expectations:
        seen = {(k, w) for k, w, n in verdict.values() if n.lower() == name.lower()}
        if not seen:
            expect_bad.append(f"no drawn face uses material {name}")
            continue
        for kind, w in sorted(seen, key=str):
            ok = kind is not None if why.lower() == "opaque" else (kind is None and why.lower() in w.lower())
            print(f"  material {name}: {'see-through' if kind is None else 'opaque'} ({w})"
                  f"{'' if ok else '  <- expected ' + why}")
            if not ok:
                expect_bad.append(f"material {name} is {'see-through' if kind is None else 'opaque'} ({w}), "
                                  f"expected {why}")
    for line in expect_bad:
        print(f"  EXPECT-MATERIAL {line}")
    tri_lo = tris.min(axis=1) if len(tris) else np.zeros((0, 3))
    tri_hi = tris.max(axis=1) if len(tris) else np.zeros((0, 3))

    leaves_of = {}
    for li, lf in enumerate(occ.leafs):
        if lf[1] >= 0 and not lf[0] & CONTENTS_SOLID:
            leaves_of.setdefault(lf[1], []).append(li)
    portals_of = {}
    try:
        prt_portals = read_prt(prt)
    except (OSError, ValueError, IndexError) as e:
        print(f"error: portal file {prt}: {e}", file=sys.stderr)
        return 2
    for c0, c1, pts in prt_portals:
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
            return q if occ.leafs[occ.point_leaf(q)][1] == c and empty_point(q) else None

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
                            inside = occ.leafs[occ.point_leaf(q)][1] == c and (
                                kind == "portal" or occ.leafs[occ.point_leaf(tuple(p - n * 0.25))][1] == c)
                            if inside and empty_point(q):
                                out.append(q)
        if len(out) > args.samples:
            out = [out[int(k * len(out) / args.samples)] for k in range(args.samples)]
        if not out:
            solid_clusters.add(c)
        return out

    def trace_pair(a, b):
        """(status, payload, segments traced): "solid" (a cluster has no air: nothing to see),
        "unchecked" (a cluster has no sample point), "clear" (payload: the first segment that no
        occluder and no solid stops) or "blocked" (every sampled segment is stopped)."""
        A, B = samples(a), samples(b)
        if (not A and a in solid_clusters) or (not B and b in solid_clusters):
            return "solid", None, 0
        if not A or not B:
            return "unchecked", 'both' if not A and not B else (a if not A else b), 0
        P = np.array([p for p in A for _ in B])
        Q = np.array([q for _ in A for q in B])
        lo = np.minimum(P.min(axis=0), Q.min(axis=0)) - 1
        hi = np.maximum(P.max(axis=0), Q.max(axis=0)) + 1
        sel = np.all((tri_hi >= lo) & (tri_lo <= hi), axis=1) if len(tris) else np.zeros(0, dtype=bool)
        blocked = segments_blocked_by_tris(P, Q, tris[sel], nrms[sel], two[sel])
        for k in np.nonzero(~blocked)[0]:
            if not occ.segment_in_solid(tuple(P[k]), tuple(Q[k])):
                return "clear", (P[k], Q[k]), len(P)
        return "blocked", None, len(P)

    def seg_text(p, q):
        return f"({p[0]:.2f} {p[1]:.2f} {p[2]:.2f}) -> ({q[0]:.2f} {q[1]:.2f} {q[2]:.2f})"

    wrong, unchecked, solid_pairs = [], [], []
    checked_segments = 0
    for (a, b) in pairs:
        status, info, nseg = trace_pair(a, b)
        checked_segments += nseg
        if status == "solid":
            solid_pairs.append([a, b])
        elif status == "unchecked":
            print(f"  UNCHECKED {a}<->{b}: no sample point in {info}")
            unchecked.append([a, b])
        elif status == "clear":
            wrong.append({"pair": [a, b], "from": list(map(float, info[0])), "to": list(map(float, info[1]))})
            print(f"  WRONGLY REMOVED {a}<->{b}: clear segment {seg_text(*info)}")
    # pairs the flow keeps and that are known to be visible: the other side of the check. A removed
    # pair shows that a face is not wrongly an occluder only where a pair was dropped; a kept pair
    # shows this script's own see-through rules: a material it wrongly called opaque would stop
    # every segment of a pair that is visible through a window of glass, a card, a fade
    kept_bad, kept_ok = [], []
    for (a, b) in kept_pairs:
        if not all((rows_o[x] >> y) & 1 for x, y in ((a, b), (b, a))):
            print(f"  KEPT {a}<->{b}: the occluder run does not keep this pair (not in both PVS rows)")
            kept_bad.append([a, b])
            continue
        status, info, nseg = trace_pair(a, b)
        checked_segments += nseg
        if status == "clear":
            kept_ok.append([a, b])
            print(f"  KEPT {a}<->{b}: clear segment {seg_text(*info)}")
        else:
            why = {"blocked": "every sampled segment is stopped by this script's opaque faces or solid",
                   "solid": "a cluster has no air", "unchecked": f"no sample point in {info}"}[status]
            print(f"  NO CLEAR SEGMENT {a}<->{b}: {why}")
            kept_bad.append([a, b])
    print(f"{len(pairs)} pairs, {checked_segments} segments traced: {len(wrong)} wrongly removed, "
          f"{len(unchecked)} unchecked, {len(solid_pairs)} with a solid cluster (nothing to see), "
          f"{len(fails)} disagreements"
          + (f", {len(kept_pairs)} kept pairs: {len(kept_bad)} with no clear segment" if kept_pairs else "")
          + (f", {len(expect_bad)} material expectations failed" if expectations else ""))
    if args.json:
        with open(args.json, "w") as f:
            json.dump({"clusters": len(rows_b), "removed": total, "gained": len(gained),
                       "checked": len(pairs), "segments": checked_segments, "wrong": wrong,
                       "unchecked": unchecked, "solid_cluster_pairs": solid_pairs,
                       "disagreements": fails, "opaque_unused": [planar_unused, disp_unused],
                       "kept_clear": kept_ok, "kept_no_clear": kept_bad,
                       "expect_material_failed": expect_bad}, f, indent=1)
    return 2 if wrong or unchecked or fails or kept_bad or expect_bad else 0


if __name__ == "__main__":
    sys.exit(main())
