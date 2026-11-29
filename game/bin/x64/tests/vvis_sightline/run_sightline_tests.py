#!/usr/bin/env python3
"""
run_sightline_tests -- vvis_optix must keep cluster pairs that a straight sight line connects.

    python run_sightline_tests.py                             # the fixtures next to this script
    python run_sightline_tests.py --game <dir> --bin <dir containing vvis_optix.exe>
    python run_sightline_tests.py --keep                      # keep the temporary folder

Issue #89: the default (exact) portal flow used to clip with 32-bit float windings and separator
planes (src/utils/vvis/flow.cpp, ClipToSeperators / ChopWinding).  On long, grazing portal chains
the rounding decided a side test wrongly and the flow dropped a cluster pair that is plainly
visible.  The flow's geometry is double now; this harness keeps it from going back.

Each fixture is a portal file cut out of a real map (the fightspace ones from gm_fightspace_redux
without func_viscluster): only the clusters and portals of one portal chain, renumbered, so the
chain is the only route from its first cluster to its last.  Coordinates are the source .prt text,
unchanged.  The .json beside it lists the expected pairs, and for each one a straight segment and
a margin.  smalltown_repeated_point is another way to lose such a pair (issue #110): a portal
whose first two points coincide used to get no plane, which closed it.

Per fixture:
    proof   checked in exact arithmetic (fractions.Fraction on the decimal text of the .prt)
            before VVIS runs: the segment crosses the pair's portals in order, each in the
            direction of the chain, each strictly inside the polygon by at least the margin.
            So the pair is truly visible, whatever VVIS says.  A broken proof is an ERROR.
    A->B    cluster A's PVS row contains cluster B, after one default-flow VVIS run
    B->A    cluster B's PVS row contains cluster A
    threads the PVS rows are the same after a second run with -threads 1 (these chains are where
            rounding decides, so they are the ones to show the result does not depend on threads)
One more case, "options", takes no fixture; it checks how VVIS parses three kinds of option
(issue #130); every case exits 1, either refused in parsing or, when accepted, at the missing map:
    radius  a -radius_override value that is not a positive number (0, a negative, text, trailing
            text, NaN, infinity) is refused.  atof gave those a radius of
            0, which culls every portal pair and finished with a near-empty PVS and no warning.
    mpi     the old VMPI options still parse (VVIS warns and ignores them), but only the real names:
            a value that starts with "-" goes with its option, a value-taking option's value is
            never the map, a name that only starts with -mpi is an unknown option, and a flag takes
            no value.

VVIS runs on a copy of the BSP of ../vvis_mergeflow/fixtures (it needs a BSP beside the portal
file; only the portal file drives the flow), with the visibility lump emptied first.  The portal
file must have at least as many clusters as that BSP: VVIS sizes the cluster table from the
portal file, and the BSP's leaves index it after the flow (PAS, water distance, fog volumes).

The "occluders" cases (issue #98) compile the maps of occluder_fixtures.py with vbsp_lmo (from
--bin), add the fixture's pak files (materials VBSP never sees) to the BSP's pakfile, and check vvis
-occluders on them: a func_detail wall that closes a hall, a two-sided card, a slanted wall far from
the origin and a displacement ridge (one or two sewn) between two valleys must cut the far pair,
and the variants (a slot in the wall, see-through or undrawn materials, a one-sided card seen from
behind, a low or translucent ridge) must keep it.  Per fixture:
    plain   without -occluders, the two far areas' clusters see each other (else the fixture
            proves nothing; a failure here is an ERROR)
    occl    with -occluders, the pair is gone from both rows (closed wall, ridge) or still in both
    threads with -occluders, -threads 1 writes a byte-identical visibility lump
    merge   with -occluders -mergeflow (the other flow, its own hook), the pair is removed or kept
            the same way
    sound   .agents/scripts/vvis_occluder_check.py finds no segment between the clusters of any
            pair -occluders removed that misses every occluder and solid, and no face vvis used
            that its own material table calls see-through (it trusts neither the flow's test nor
            vvis's choice of occluders); for a kept pair a straight line connects it also
            requires a clear sampled segment between the far clusters (--kept: a material the
            checker wrongly calls opaque would stop them all) and, for a fixture whose material
            is meant to be see-through for a named reason, that the checker says that reason
    why     (fixtures with a named reason) vvis's own -v line for the wall's material says the
            same reason: the rule decided, not "material file missing" (a patch whose include
            did not resolve would keep the pair too)
The "rules" case (issue #192) tests the checker's see-through rules themselves: one wall material
after another goes into the pakfile of the hall_detail_glass map (and the texinfo flags of the
wall's faces for the texinfo rules), and for each the checker must find a clear segment between
the far clusters with all its rules on (and say the intended reason) and none with the rule that
makes the material see-through switched off (--disable-rule).  Every rule of the checker must be
pinned by some variant.

Exit code: 0 every check passed; 1 at least one check failed and nothing errored; 2 a VVIS run,
the PVS read or a proof failed, or a usage error.  A temporary folder with a non-passing case is
kept (its path is printed).
"""
from __future__ import annotations
import os

import argparse
import concurrent.futures
import contextlib
import io
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import zipfile
from fractions import Fraction
from pathlib import Path
from typing import List, Sequence, Tuple

THIS_DIR = Path(__file__).resolve().parent
sys.dont_write_bytecode = True                                 # a test run must not leave a __pycache__ in x64
sys.path[:0] = [str(Path(__file__).resolve().parents[2] / 'scripts' / p) for p in ('lib', '.')]  # python -I drops the script's folder
import binpaths  # noqa: E402
X64_DIR = binpaths.BIN                                         # game/bin/x64

from bsp_diff_visibility import BSPVisibility                  # noqa: E402
sys.path.insert(0, str(THIS_DIR))
import occluder_fixtures                                       # noqa: E402

FIXTURE_DIR = THIS_DIR / "fixtures"
BSP_SOURCE = THIS_DIR.parent / "vvis_mergeflow" / "fixtures" / "validation.bsp"
# The Steam library differs per machine (the dev box has it on E:, Server1 on C:).
STEAM_COMMON = os.environ.get("SEMT_STEAM_COMMON", r"E:\Steam\steamapps\common")
DEFAULT_GAME = os.path.join(STEAM_COMMON, "Source SDK Base 2013 Multiplayer", "sourcetest")
VVIS_NAME = "vvis_optix.exe"
VBSP_NAME = "vbsp_lmo.exe"
OCCLUDER_CHECK = binpaths.REPO / ".agents" / "scripts" / "vvis_occluder_check.py"
LUMP_ENTITIES, LUMP_VISIBILITY, LUMP_PAKFILE = 0, 4, 40
LUMP_TEXDATA, LUMP_TEXINFO, LUMP_TEXSTRDATA, LUMP_TEXSTRTABLE = 2, 6, 43, 44


class RunError(Exception):
    """A VVIS run, a PVS read or a proof failed, so the case's checks mean nothing (ERROR)."""


def usage_error(msg: str):
    print(f"usage error: {msg}", file=sys.stderr)
    raise SystemExit(2)


def describe_exit(rc: int) -> str:
    return f"0x{rc & 0xFFFFFFFF:08X}" if rc < 0 or rc >= 0x80000000 else str(rc)


# ---------------------------------------------------------------------------
# the portal file and the proof (exact arithmetic)
# ---------------------------------------------------------------------------
def read_prt(path: Path) -> Tuple[int, List[Tuple[int, int, List[List[Fraction]]]]]:
    """(cluster count, [(cluster 0, cluster 1, points)]) with every coordinate an exact Fraction."""
    lines = path.read_text().splitlines()
    if not lines or lines[0].strip() != "PRT1":
        raise RunError(f"{path.name} is not a PRT1 portal file")
    nclusters, nportals = int(lines[1]), int(lines[2])
    body = [l for l in lines[3:] if l.strip()]
    if len(body) != nportals:
        raise RunError(f"{path.name}: header says {nportals} portals, file has {len(body)}")
    portals = []
    for i, line in enumerate(body):
        m = re.match(r"\s*(\d+)\s+(\d+)\s+(\d+)\s+(.*)$", line)
        pts = [[Fraction(c) for c in t.split()] for t in re.findall(r"\(([^)]*)\)", m.group(4))] if m else []
        if not m or len(pts) != int(m.group(1)) or len(pts) < 3 or any(len(p) != 3 for p in pts):
            raise RunError(f"{path.name}: cannot parse portal {i}")
        portals.append((int(m.group(2)), int(m.group(3)), pts))
    return nclusters, portals


def _sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def check_proof(portals, pair) -> float:
    """Raise RunError unless the pair's segment crosses its portals in order, in the chain's
    direction, strictly inside each by the margin.  Returns the least margin found (approximate)."""
    a, b = [[Fraction(c) for c in p] for p in pair["segment"]]
    margin = Fraction(pair["margin"])
    if margin <= 0:
        raise RunError("proof margin must be positive")
    d = _sub(b, a)
    cluster, last_t, least = pair["from"], Fraction(0), None
    for k, pi in enumerate(pair["portals"]):
        l0, l1, pts = portals[pi]
        if cluster not in (l0, l1):
            raise RunError(f"proof: portal {pi} does not touch cluster {cluster}")
        nxt = l1 if cluster == l0 else l0
        # The winding's own orientation, summed over its fan so that a repeated point or three
        # points on one line at the start (VBSP writes those) still leave a normal.
        n = [Fraction(0), Fraction(0), Fraction(0)]
        for i in range(1, len(pts) - 1):
            c = _cross(_sub(pts[i], pts[0]), _sub(pts[i + 1], pts[0]))
            n = [n[0] + c[0], n[1] + c[1], n[2] + c[2]]
        if _dot(n, n) == 0 or any(_dot(n, _sub(p, pts[0])) != 0 for p in pts):
            raise RunError(f"proof: portal {pi} is degenerate or not planar")
        for i in range(len(pts)):                                 # convex: no corner turns the other way
            turn = _cross(_sub(pts[(i + 1) % len(pts)], pts[i]), _sub(pts[(i + 2) % len(pts)], pts[i]))
            if _dot(turn, n) < 0:
                raise RunError(f"proof: portal {pi} is not convex")
        # VVIS (LoadPortals): the portal from the line's first cluster to its second faces
        # -(p0-p1)x(p2-p1) = n.  The segment must cross from `cluster` into `nxt`.
        dn = _dot(d, n)
        if not ((dn > 0) if cluster == l0 else (dn < 0)):
            raise RunError(f"proof: the segment crosses portal {pi} against the chain direction")
        sa, sb = _dot(n, _sub(a, pts[0])), _dot(n, _sub(b, pts[0]))
        t = sa / (sa - sb)
        if not (last_t < t < 1) or (k == 0 and t <= 0):
            raise RunError(f"proof: portal {pi} is not crossed after the previous one, inside the segment")
        x = [a[j] + t * d[j] for j in range(3)]
        n2 = _dot(n, n)
        for i in range(len(pts)):
            e = _sub(pts[(i + 1) % len(pts)], pts[i])
            if _dot(e, e) == 0:
                continue                                          # a repeated point bounds nothing
            s = _dot(_cross(e, _sub(x, pts[i])), n)               # = (distance to edge line) * |e| * |n|
            if s <= 0 or s * s < margin * margin * _dot(e, e) * n2:
                raise RunError(f"proof: the crossing of portal {pi} is not inside it by {pair['margin']}")
            dist = float(s) / (float(_dot(e, e)) ** 0.5 * float(n2) ** 0.5)
            least = dist if least is None else min(least, dist)
        cluster, last_t = nxt, t
    if cluster != pair["to"]:
        raise RunError(f"proof: the portals lead to cluster {cluster}, not {pair['to']}")
    return least


# ---------------------------------------------------------------------------
# running VVIS
# ---------------------------------------------------------------------------
def lump(data: bytes, index: int) -> bytes:
    ofs, length = struct.unpack_from("<ii", data, 8 + 16 * index)
    return data[ofs:ofs + length]


def prepare_bsp(dst: Path, prt_clusters: int) -> None:
    """Copy the shared BSP, check it is safe and meaningful to pair, empty its visibility lump."""
    data = BSP_SOURCE.read_bytes()
    vis = lump(data, LUMP_VISIBILITY)
    bsp_clusters = struct.unpack_from("<i", vis, 0)[0] if len(vis) >= 4 else 0
    if bsp_clusters <= 0 or prt_clusters < bsp_clusters:
        raise RunError(f"the portal file has {prt_clusters} clusters, {BSP_SOURCE.name} has {bsp_clusters}: "
                       f"pad the portal file's cluster count to at least that")
    if b"env_fog_controller" in lump(data, LUMP_ENTITIES):
        raise RunError(f"{BSP_SOURCE.name} has an env_fog_controller, so VVIS would cull by radius")
    dst.write_bytes(data)
    with open(dst, "r+b") as f:                                # header entry 4: fileofs, then filelen
        f.seek(8 + 16 * LUMP_VISIBILITY + 4)
        f.write((0).to_bytes(4, "little"))


def run_vvis(bin_dir: Path, game: str, bsp: Path, timeout: float, extra: Sequence[str] = ()) -> None:
    cmd = [str(bin_dir / VVIS_NAME), "-game", game, *extra, str(bsp)]
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace",
                              timeout=timeout, cwd=str(bin_dir))
    except subprocess.TimeoutExpired:
        raise RunError(f"vvis timed out after {timeout:.0f}s") from None
    except OSError as exc:
        raise RunError(f"cannot execute {cmd[0]}: {exc}") from None
    bsp.with_suffix(".vvis.out").write_text(f"$ {' '.join(cmd)}\nexit {proc.returncode}\n--- stdout ---\n"
                                            f"{proc.stdout}\n--- stderr ---\n{proc.stderr}\n", encoding="utf-8")
    if proc.returncode != 0:
        tail = " | ".join((proc.stdout + proc.stderr).strip().splitlines()[-2:])
        raise RunError(f"vvis exited {describe_exit(proc.returncode)}: {tail}")


def read_pvs_rows(bsp: Path) -> List[int]:
    try:
        vis = BSPVisibility(str(bsp))
        if vis.num_clusters <= 0:
            raise RunError(f"{bsp.name} has no visibility lump after vvis")
        return [int.from_bytes(vis.decompress_pvs(i), "little") for i in range(vis.num_clusters)]
    except (OSError, ValueError, IndexError) as exc:
        raise RunError(f"cannot read the PVS of {bsp.name}: {type(exc).__name__}: {exc}") from None


def point_cluster(bsp: Path, p: Sequence[float]) -> int:
    """The cluster of the leaf holding point p (world model's tree), or -1."""
    data = bsp.read_bytes()
    planes, nodes, leafs, models = (lump(data, i) for i in (1, 5, 10, 14))
    leaf_size = 32 if struct.unpack_from("<i", data, 8 + 16 * 10 + 8)[0] == 1 else 56
    node = struct.unpack_from("<i", models, 36)[0]                # dmodel_t.headnode
    while node >= 0:
        planenum, c0, c1 = struct.unpack_from("<3i", nodes, node * 32)
        nx, ny, nz, dist = struct.unpack_from("<4f", planes, planenum * 20)
        node = c0 if nx * p[0] + ny * p[1] + nz * p[2] - dist >= 0 else c1
    contents, cluster = struct.unpack_from("<ih", leafs, (-1 - node) * leaf_size)
    return -1 if contents & 1 else cluster


def add_pak(bsp: Path, files: dict, remove=()) -> None:
    """Adds files ({path: text}) to the BSP's pakfile lump, replacing entries of the same name and
    dropping those in `remove`: a stored zip with the old entries and these, appended to the file
    (the old lump's bytes stay unreferenced; vvis rewrites the file)."""
    data = bytearray(bsp.read_bytes())
    ofs, length = struct.unpack_from("<ii", data, 8 + 16 * LUMP_PAKFILE)
    buf = io.BytesIO()
    replaced = {n.lower() for n in list(files) + list(remove)}
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_STORED) as out:
        if length:
            with zipfile.ZipFile(io.BytesIO(bytes(data[ofs:ofs + length]))) as old:
                for info in old.infolist():
                    if info.filename.lower() not in replaced:
                        out.writestr(info.filename, old.read(info))
        for name, text in files.items():
            out.writestr(name, text.encode("utf-8"))
    blob = buf.getvalue()
    new_ofs = (len(data) + 3) & ~3
    data += b"\0" * (new_ofs - len(data)) + blob
    struct.pack_into("<iiii", data, 8 + 16 * LUMP_PAKFILE, new_ofs, len(blob), 0, 0)
    bsp.write_bytes(bytes(data))


def set_texinfo_flags(bsp: Path, material: str, flags: int) -> int:
    """ORs `flags` into every texinfo whose material (texdata name) is `material`, in the BSP file;
    returns how many texinfos that was.  The flags a VBSP that read the material would have set."""
    data = bytearray(bsp.read_bytes())

    def lmp(i: int):
        return struct.unpack_from("<ii", data, 8 + 16 * i)

    texinfo_ofs, texinfo_len = lmp(LUMP_TEXINFO)
    texdata_ofs, texdata_len = lmp(LUMP_TEXDATA)
    str_ofs, str_len = lmp(LUMP_TEXSTRDATA)
    tab_ofs, tab_len = lmp(LUMP_TEXSTRTABLE)
    table = struct.unpack_from(f"<{tab_len // 4}i", data, tab_ofs)
    strings = bytes(data[str_ofs:str_ofs + str_len])
    names = []
    for o in range(texdata_ofs, texdata_ofs + texdata_len // 32 * 32, 32):
        start = table[struct.unpack_from("<i", data, o + 12)[0]]
        names.append(strings[start:strings.index(b"\0", start)].decode("latin-1").lower())
    hit = 0
    for o in range(texinfo_ofs, texinfo_ofs + texinfo_len // 72 * 72, 72):
        if names[struct.unpack_from("<i", data, o + 68)[0]] == material.lower():
            struct.pack_into("<i", data, o + 64, struct.unpack_from("<i", data, o + 64)[0] | flags)
            hit += 1
    bsp.write_bytes(bytes(data))
    return hit


def vvis_material_line(out_file: Path, material: str):
    """(verdict, reason) of vvis -v's line "occluder material NAME: VERDICT (REASON)" for material
    in the log vvis wrote, or None."""
    m = re.search(r"occluder material " + re.escape(material) + r": (no|one-sided|two-sided) \((.*)\)",
                  out_file.read_text(encoding="utf-8", errors="replace"), re.IGNORECASE)
    return (m.group(1), m.group(2)) if m else None


def run_occluder_case(fx, vmf: Path, work: Path, args) -> List[Tuple[str, bool, str]]:
    """One occluder_fixtures map: compile, add its pak files, vis without and with -occluders, check
    the far pair."""
    name, far, removed, pak = fx.name, fx.far, fx.removed, fx.pak
    vbsp = args.bin / VBSP_NAME
    if not vbsp.is_file():
        raise RunError(f"{VBSP_NAME} not found in {args.bin}")
    try:
        proc = subprocess.run([str(vbsp), "-game", args.game, str(vmf)], capture_output=True, text=True,
                              encoding="utf-8", errors="replace", timeout=args.timeout, cwd=str(args.bin))
    except (subprocess.TimeoutExpired, OSError) as exc:
        raise RunError(f"cannot run {VBSP_NAME}: {exc}") from None
    src = vmf.with_suffix(".bsp")
    if proc.returncode != 0 or not src.is_file() or not src.with_suffix(".prt").is_file():
        raise RunError(f"{VBSP_NAME} exited {describe_exit(proc.returncode)} without a BSP and portal file")
    if fx.post:
        fx.post(src)
    if pak:
        add_pak(src, pak)
    runs = {}
    plan = [("plain", []), ("occl", ["-occluders", "-occluderdump", str(work / "occl.txt")]
                            + (["-v"] if fx.why else []))]
    if fx.full:
        plan += [("threads", ["-occluders", "-threads", "1"]), ("merge", ["-occluders", "-mergeflow"])]
    for label, extra in plan:
        bsp = work / label / f"{name}.bsp"
        bsp.parent.mkdir(parents=True)
        shutil.copyfile(src, bsp)
        shutil.copyfile(src.with_suffix(".prt"), bsp.with_suffix(".prt"))
        run_vvis(args.bin, args.game, bsp, args.timeout, extra)
        runs[label] = bsp
    a, b = (point_cluster(runs["plain"], p) for p in far)
    if a < 0 or b < 0 or a == b:
        raise RunError(f"the far points are in clusters {a} and {b}: the fixture is broken")
    plain, occl = read_pvs_rows(runs["plain"]), read_pvs_rows(runs["occl"])
    if not ((plain[a] >> b) & 1 and (plain[b] >> a) & 1):
        raise RunError(f"without -occluders clusters {a} and {b} do not see each other: the fixture proves nothing")
    checks = [("plain", True, f"without -occluders clusters {a} (area A) and {b} (area B) see each other")]
    kept = [bool((occl[x] >> y) & 1) for x, y in ((a, b), (b, a))]
    ok = (not any(kept)) if removed else all(kept)
    checks.append(("occl", ok, f"with -occluders {a}->{b} is {'kept' if kept[0] else 'removed'}, {b}->{a} is "
                               f"{'kept' if kept[1] else 'removed'} (want {'removed' if removed else 'kept'})"))
    if fx.full:
        same = lump(runs["occl"].read_bytes(), LUMP_VISIBILITY) == lump(runs["threads"].read_bytes(), LUMP_VISIBILITY)
        checks.append(("threads", same, f"the -occluders visibility lump is "
                                        f"{'byte-identical' if same else 'DIFFERENT'} at -threads 1"))
        merge = read_pvs_rows(runs["merge"])
        mkept = [bool((merge[x] >> y) & 1) for x, y in ((a, b), (b, a))]
        ok = (not any(mkept)) if removed else all(mkept)
        checks.append(("merge", ok, f"with -occluders -mergeflow {a}->{b} is {'kept' if mkept[0] else 'removed'}, "
                                    f"{b}->{a} is {'kept' if mkept[1] else 'removed'}"))
    if fx.why:
        line = vvis_material_line(runs["occl"].with_suffix(".vvis.out"), fx.material)
        ok = line is not None and ((line[0].lower() != "no") if fx.why == "opaque"
                                   else (line[0].lower() == "no" and fx.why.lower() in line[1].lower()))
        checks.append(("why", ok, f"vvis -v says {fx.material}: {line[0] + ' (' + line[1] + ')' if line else '(no line)'}"
                                  f", wanted {fx.why}"))
    args.artifacts[name] = {"plain": runs["plain"], "occl": runs["occl"], "a": a, "b": b}
    extra_check = []
    if not removed and fx.visible:
        extra_check += ["--kept", f"{a},{b}"]
    if fx.why:
        extra_check += ["--expect-material", f"{fx.material}={fx.why_check or fx.why}"]
    if OCCLUDER_CHECK.is_file():
        try:
            proc = subprocess.run([sys.executable, "-I", str(OCCLUDER_CHECK), "--base", str(runs["plain"]),
                                   "--occ", str(runs["occl"]), "--occluders", str(work / "occl.txt"),
                                   "--game", args.game, *extra_check],
                                  capture_output=True, text=True, encoding="utf-8", errors="replace",
                                  timeout=args.timeout)
        except (subprocess.TimeoutExpired, OSError) as exc:
            raise RunError(f"cannot run {OCCLUDER_CHECK.name}: {exc}") from None
        (work / "sound.out").write_text(proc.stdout + proc.stderr, encoding="utf-8")
        last = (proc.stdout.strip().splitlines() or ["(no output)"])[-1]
        checks.append(("sound", proc.returncode == 0, f"{OCCLUDER_CHECK.name} exit {proc.returncode}: {last}"))
    else:
        checks.append(("sound", False, f"missing {OCCLUDER_CHECK}"))
    return checks


BAD_RADIUS_VALUES = ["0", "-5", "abc", "4096x", "nan", "inf"]

# (check, VVIS arguments before the map, whether the options are accepted).  Every case exits 1:
# accepted options get as far as failing to open no_such_map, refused ones stop before that.
REACHED_MAP = "Error opening"
OPTION_CASES = [("radius", ["-radius_override", v], False) for v in BAD_RADIUS_VALUES] + [
    ("mpi", ["-mpi_Verbose", "-1"], True),    # a value that starts with "-" goes with its option
    ("mpi", ["-mpi_pw"], False),              # a value-taking option's value is not the map
    ("mpi", ["-mpiXYZ"], False),              # only the real names are accepted
    ("mpi", ["-mpi_Graphics", "7"], False),   # a flag takes no value
]


def run_options(args, work: Path) -> List[Tuple[str, bool, str]]:
    """Bad -radius_override values and the -mpi... options are parsed as described in OPTION_CASES."""
    work.mkdir(parents=True)
    checks = []
    for check, extra, accepted in OPTION_CASES:
        cmd = [str(args.bin / VVIS_NAME), "-game", args.game, *extra, str(work / "no_such_map")]
        try:
            proc = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace",
                                  timeout=args.timeout, cwd=str(work))
        except (subprocess.TimeoutExpired, OSError) as exc:
            raise RunError(f"cannot run {cmd[0]}: {exc}") from None
        out = proc.stdout + proc.stderr
        reached = REACHED_MAP in out
        ok = proc.returncode == 1 and reached == accepted
        checks.append((check, ok, f"{' '.join(extra)}: exit {describe_exit(proc.returncode)}, "
                                  f"{'reached' if reached else 'stopped before'} the map"))
    return checks


# ---------------------------------------------------------------------------
# the checker's own see-through rules (occluder_fixtures.RULE_VARIANTS)
# ---------------------------------------------------------------------------
def checker_run(ck, argv: List[str]) -> Tuple[int, str]:
    """Runs vvis_occluder_check.main(argv) in this process: (exit code, everything it printed)."""
    out = io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
        try:
            rc = ck.main(argv)
        except SystemExit as exc:                              # argparse: usage errors exit
            rc = exc.code if isinstance(exc.code, int) else 2
    return rc, out.getvalue()


def rule_variant_job(job: dict) -> Tuple[bool, str]:
    """In a worker process: one RuleVariant on its own copy of the compiled template map.  The
    checker with all its rules on must find a clear segment between the far clusters and say the
    intended reason (a control, an opaque wall, must find none); with each rule set of `pins`
    switched off it must find none (or, for `pins_expect`, must call the material otherwise)."""
    try:
        sys.path.insert(0, str(OCCLUDER_CHECK.parent))
        import vvis_occluder_check as ck                       # noqa: E402 -- needs numpy
        work = Path(job["work"])
        work.mkdir(parents=True)
        bsp = work / "variant.bsp"
        shutil.copyfile(job["occl"], bsp)
        shutil.copyfile(Path(job["occl"]).with_suffix(".prt"), bsp.with_suffix(".prt"))
        files = dict(job["extra"])
        if job["vmt"] is not None:
            files[occluder_fixtures.RULE_VMT] = job["vmt"]
        add_pak(bsp, files, remove=[] if job["vmt"] is not None else [occluder_fixtures.RULE_VMT])
        if job["texflags"] and set_texinfo_flags(bsp, occluder_fixtures.RULE_MATERIAL, job["texflags"]) == 0:
            return False, "the wall has no texinfo to set the flags on"
        kept = ["--base", job["plain"], "--occ", str(bsp), "--game", job["game"], "--kept", f"{job['a']},{job['b']}"]
        expect = ["--expect-material", f"{occluder_fixtures.RULE_MATERIAL}={job['why']}"]
        rc, out = checker_run(ck, kept + expect)
        if job["control"]:
            if not (rc == 2 and "NO CLEAR SEGMENT" in out and "EXPECT-MATERIAL" not in out):
                return False, f"an opaque wall: wanted no clear segment and the reason opaque, exit {rc}: {out.strip().splitlines()[-1:]}"
            return True, "opaque wall: no clear segment (so every variant's wall blocks unless a rule frees it)"
        if rc != 0 or "EXPECT-MATERIAL" in out:
            tail = [l for l in out.splitlines() if "NO CLEAR" in l or "EXPECT-MATERIAL" in l or "error" in l.lower()]
            return False, f"all rules on: exit {rc}, {tail[:2]}"
        notes = [f"clear segment, {job['why']}"]
        for rules, via_expect in [(r, False) for r in job["pins"]] + [(r, True) for r in job["pins_expect"]]:
            off = [x for r in rules for x in ("--disable-rule", r)]
            rc, out = checker_run(ck, kept + (expect if via_expect else []) + off)
            marker = "EXPECT-MATERIAL" if via_expect else "NO CLEAR SEGMENT"
            if rc != 2 or marker not in out:
                return False, (f"with {'+'.join(rules)} switched off the check still passes (exit {rc}): "
                               f"nothing needs that rule")
            notes.append(f"{'+'.join(rules)} off: fails")
        return True, "; ".join(notes)
    except Exception as exc:                                   # noqa: BLE001 -- reported as this variant's failure
        return False, f"unexpected {type(exc).__name__}: {exc}"


def run_rules_case(args, work: Path) -> List[Tuple[str, bool, str]]:
    """Every see-through rule of the checker has a variant that needs it, and the variants pass."""
    tpl = args.artifacts.get(occluder_fixtures.RULE_TEMPLATE)
    if tpl is None:                                            # the template's case did not run: run it now
        (fx, vmf), = occluder_fixtures.write_all(work / "template_maps", {occluder_fixtures.RULE_TEMPLATE})
        run_occluder_case(fx, vmf, work / "template", args)
        tpl = args.artifacts[occluder_fixtures.RULE_TEMPLATE]
    proc = subprocess.run([sys.executable, "-I", str(OCCLUDER_CHECK), "--base", "-", "--occ", "-", "--game", "-",
                           "--list-rules"], capture_output=True, text=True, timeout=args.timeout)
    known = set(proc.stdout.split())
    variants = occluder_fixtures.RULE_VARIANTS
    pinned = {r for v in variants for rules in v.pins + v.pins_expect for r in rules}
    checks = [("coverage", bool(known) and known == pinned,
               f"{len(known)} rules in the checker, {len(pinned)} pinned by a variant"
               + (f"; not pinned: {sorted(known - pinned)}" if known - pinned else "")
               + (f"; unknown: {sorted(pinned - known)}" if pinned - known else ""))]
    jobs = [dict(work=str(work / f"variant_{i:02d}"), occl=str(tpl["occl"]), plain=str(tpl["plain"]), a=tpl["a"],
                 b=tpl["b"], game=args.game, vmt=v.vmt, extra=v.extra, texflags=v.texflags, why=v.why,
                 pins=v.pins, pins_expect=v.pins_expect, control=v.control) for i, v in enumerate(variants)]
    with concurrent.futures.ProcessPoolExecutor(max_workers=args.jobs) as pool:
        for v, (ok, detail) in zip(variants, pool.map(rule_variant_job, jobs)):
            checks.append(("rule", ok, f"{v.name}: {detail}"))
    return checks


# ---------------------------------------------------------------------------
# one fixture
# ---------------------------------------------------------------------------
def run_case(prt_src: Path, spec: dict, work: Path, args) -> List[Tuple[str, bool, str]]:
    nclusters, portals = read_prt(prt_src)
    checks = []
    for pair in spec["pairs"]:
        least = check_proof(portals, pair)
        checks.append(("proof", True, f"segment {pair['from']}->{pair['to']} crosses {len(pair['portals'])} "
                                      f"portals, each inside by >= {pair['margin']} (least {least:.3f})"))
    work.mkdir(parents=True)
    bsp = work / f"{prt_src.stem}.bsp"
    prepare_bsp(bsp, nclusters)
    shutil.copyfile(prt_src, bsp.with_suffix(".prt"))         # VVIS finds the portal file by the BSP's name
    run_vvis(args.bin, args.game, bsp, args.timeout)
    rows = read_pvs_rows(bsp)
    if len(rows) != nclusters:
        raise RunError(f"the PVS has {len(rows)} clusters, the portal file {nclusters}")
    for pair in spec["pairs"]:
        a, b = pair["from"], pair["to"]
        for x, y in ((a, b), (b, a)):
            seen = bool((rows[x] >> y) & 1)
            checks.append((f"{x}->{y}", seen, f"cluster {x}'s PVS row {'contains' if seen else 'is MISSING'} "
                                              f"cluster {y}"))
    one = work / "threads1" / bsp.name
    one.parent.mkdir()
    prepare_bsp(one, nclusters)
    shutil.copyfile(prt_src, one.with_suffix(".prt"))
    run_vvis(args.bin, args.game, one, args.timeout, ["-threads", "1"])
    one_rows = read_pvs_rows(one)
    if len(one_rows) != len(rows):
        raise RunError(f"the -threads 1 PVS has {len(one_rows)} clusters, the default run {len(rows)}")
    differing = sum(a != b for a, b in zip(rows, one_rows))
    checks.append(("threads", differing == 0, f"{differing} of {len(rows)} PVS rows differ between the default "
                                              f"thread count and -threads 1"))
    return checks


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Check that vvis_optix keeps sight-line-proven cluster pairs.",
                                 formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=__doc__.split("Per fixture")[0])
    ap.add_argument("--game", default=DEFAULT_GAME, help="game directory containing gameinfo.txt")
    ap.add_argument("--bin", default=str(X64_DIR), help=f"folder holding {VVIS_NAME} (default: game/bin/x64)")
    ap.add_argument("--keep", action="store_true", help="keep the temporary folder (always kept when a case does not pass)")
    ap.add_argument("--timeout", type=float, default=300, help="seconds per vvis run (default 300)")
    ap.add_argument("--only", default="", help="comma-separated case names to run (a fixture, an occluder "
                    "fixture, 'options' or 'rules'); default: all")
    ap.add_argument("--jobs", type=int, default=min(8, os.cpu_count() or 4),
                    help="worker processes of the 'rules' case (default min(8, cpus))")
    args = ap.parse_args(argv)
    args.artifacts = {}                                        # per occluder fixture: what the rules case reuses
    only = {n for n in args.only.split(",") if n} or None

    args.game = str(Path(args.game).expanduser().resolve())
    args.bin = Path(args.bin).expanduser().resolve()
    if not (args.bin / VVIS_NAME).is_file():
        usage_error(f"{VVIS_NAME} not found in {args.bin}")
    if not (Path(args.game) / "gameinfo.txt").is_file():
        usage_error(f"no gameinfo.txt in {args.game}")
    if not BSP_SOURCE.is_file():
        usage_error(f"missing {BSP_SOURCE}")
    cases = []
    for prt in sorted(FIXTURE_DIR.glob("*.prt")):
        spec = prt.with_suffix(".json")
        if not spec.is_file():
            usage_error(f"fixture {prt.name} has no {spec.name} next to it")
        cases.append((prt.stem, prt, json.loads(spec.read_text())))
    if not cases:
        usage_error(f"no fixtures in {FIXTURE_DIR}")

    print(f"vvis sight-line tests: {len(cases)} fixture(s), bin={args.bin}, game={args.game}")
    tmp = Path(tempfile.mkdtemp(prefix="vvis_sightline_"))
    results = []
    try:
        jobs = [(name, lambda prt=prt, spec=spec, i=i, name=name: run_case(prt, spec, tmp / f"{i:02d}_{name}", args))
                for i, (name, prt, spec) in enumerate(cases)]
        jobs.append(("options", lambda: run_options(args, tmp / "options")))
        occ_dir = tmp / "occluder_maps"
        for fx, vmf in occluder_fixtures.write_all(occ_dir):
            jobs.append((fx.name, lambda fx=fx, vmf=vmf: run_occluder_case(fx, vmf, tmp / f"occ_{fx.name}", args)))
        jobs.append(("rules", lambda: run_rules_case(args, tmp / "rules")))
        if only is not None:
            unknown = only - {n for n, _ in jobs}
            if unknown:
                usage_error(f"--only names no case: {', '.join(sorted(unknown))}")
            jobs = [(n, j) for n, j in jobs if n in only]
        for name, job in jobs:
            print(f"  running {name}", flush=True)
            try:
                checks = job()
                results.append((name, "PASS" if all(ok for _, ok, _ in checks) else "FAIL", checks))
            except RunError as exc:
                results.append((name, "ERROR", [("run", False, str(exc))]))
            except Exception as exc:                           # noqa: BLE001 -- one case must never sink the run
                results.append((name, "ERROR", [("run", False, f"unexpected {type(exc).__name__}: {exc}")]))
    finally:
        keep = args.keep or any(status != "PASS" for _, status, _ in results)
        if not keep:
            shutil.rmtree(tmp, ignore_errors=True)

    print()
    width = max(len(n) for n, _, _ in results) + 2
    for name, _, checks in results:
        for check, ok, detail in checks:
            state = "ERROR" if check == "run" else ("PASS" if ok else "FAIL")
            print(f"{name:<{width}}{check:<8}{state:<6}{detail}")
    n_err = sum(s == "ERROR" for _, s, _ in results)
    n_fail = sum(s == "FAIL" for _, s, _ in results)
    print(f"\nTOTALS  cases {len(results)}: {sum(s == 'PASS' for _, s, _ in results)} pass, {n_fail} fail, "
          f"{n_err} error")
    if keep:
        print(f"kept: {tmp}")
    return 2 if n_err else (1 if n_fail else 0)


if __name__ == "__main__":
    sys.exit(main())
