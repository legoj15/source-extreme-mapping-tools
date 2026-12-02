#!/usr/bin/env python3
"""List the places in a compiled map where an always-open areaportal could go (issue #97).

VBSP places no areaportals of its own. This script reads the portal file VBSP hands to
VVIS and looks for cuts: sets of doorway-sized openings that together separate two large
regions of the map with a small total opening area (a minimum cut of the cluster graph).
Nothing is compiled or changed; the output is a ranked list for a person to judge by eye,
and optionally a VMF of thin tool brushes to open in Hammer beside the map.

Usage:
  python -I experiments/prtvis/areaportal_candidates.py <map.prt> [--bsp <map.bsp>]
        [--vmf <map.vmf>] [--compare-vmf <original.vmf>]
        [--min-side 8] [--max-opening-span 512] [--max-opening-area 65536]
        [--max-openings 8] [--min-volume 0] [--top 40] [--no-collapse]
        [--json out.json] [--vmf-out cuts.vmf]
  python -I experiments/prtvis/areaportal_candidates.py --selftest

Options:
  --bsp       the compiled map, for volume weights. Every cluster is weighted with the
              summed bounding-box volume of its open leaves in the BSP's world tree
              (sliver_stats' BSP reader is reused by import, the way the scripts in this
              folder import each other). With it the sides are reported in clusters and as
              shares of the map's total open volume, the score uses the smaller side's
              volume share instead of its cluster count, and --min-volume applies. The BSP's
              cluster count must match the portal file's.
  --vmf       the map source, only to count the mapper's own func_areaportal and
              func_areaportalwindow entities. When there is at least one, the script says a
              generator would stand down on this map (the mapper's own areaportals win);
              the cuts are still listed.
  --compare-vmf  the map source with its mapper areaportals (step 8 below).
  --min-side  each of the two regions a cut separates must hold at least this many
              clusters (default 8)
  --max-opening-span, --max-opening-area  an opening whose box is longer than this in its
              plane (default 512 units) or whose area is larger (default 65536 square
              units) is uncuttable: no cut may cross it.
  --max-openings  a cut crosses at most this many openings (default 8)
  --min-volume  drop cuts whose smaller side holds less than this share of the map's volume
              (default 0: off; needs --bsp)
  --top       how many chokepoints (or, with --no-collapse, cuts) to print, write to the
              JSON and draw in the VMF (default 40)
  --no-collapse  list every cut separately; by default the cuts of one chokepoint are
              folded into one row (step 6)
  --json      the same data as the tables, machine readable: counts, the budget figures,
              "candidates" (the printed rows, each with its openings, portal indices and
              the folded-away "nested" members) and, with --compare-vmf, the matches
  --vmf-out   a VMF with one thin brush (1 unit thick, centred on the portal's plane, every
              side tools/toolsareaportal) per portal of every opening of each listed cut,
              one Hammer group and one visgroup per listed row. Look at it, do not compile
              it: these are world brushes, not func_areaportal entities.
  --selftest  check the max-flow and the Gomory-Hu tree against brute force on random
              small graphs (integer and float capacities, ties, disconnected graphs), then
              exit 1 if anything differs.
Exit code 0 on success (also when there are no cuts), 2 on a bad or unreadable input or an
unwritable output, with a one-line message.

What it does
  1. Reads the PRT1 file: clusters are the nodes of a graph, every portal is an edge
     (parallel portals stay separate edges). Portals joining a cluster to itself are
     ignored.
  2. Merges portals into openings. The BSP splits one doorway into several portals, so
     portals that lie in one plane (same normal and distance within the tolerances below,
     either facing) and share a stretch of edge are one opening. An opening's area is the
     sum of its portals' areas; its centre, normal and box come from all of its portals.
  3. Caps. An opening is uncuttable when its span (the longer side of the rectangle it
     fills in its plane) or its area is over the caps above. The caps are per opening: open
     air and most block-grid planes through open space are far over the default caps and
     cannot be cut, but a narrow corridor's cross section, or a grid plane across one, is within them
     and can be.
  4. Flow graph. Two clusters are joined by capacity: the summed area of the portals
     between them that belong to cuttable openings (each portal counts at least 1 square
     unit, so no cut is free), or infinite when any portal between them belongs to an
     uncuttable opening. Clusters joined by infinite capacity can never be separated and
     are merged into one node before anything else.
  5. Cuts. Over each connected component the Gomory-Hu tree is built (Gusfield's algorithm:
     one max-flow per node but the first, no contraction; the max-flow is Dinic's, written
     here in plain Python). Every edge of that tree is a minimum cut between its two
     ends and splits the component into two sides; those splits are the cuts. A cut is
     kept when both sides hold at least --min-side clusters (and, with --bsp, at least
     --min-volume of the map's volume) and it crosses at most --max-openings openings. A
     cut crosses an opening when some portal of the opening joins the two sides; the
     areaportal has to fill the whole opening, so a cut's area is the area of all its
     openings. Cuts that cross the same set of openings are one cut. About
     (nodes - 1) max-flows: fightspace3 (3,981 clusters) with the caps switched off, so
     that nothing merges, takes about 90 seconds; with the default caps it merges to a
     few hundred nodes and takes seconds, as do the other maps tried.
  6. Chokepoints. One doorway often comes out several times: the compiler cuts it by
     parallel planes a few units apart, and a long passage gives a cut per cross section.
     Cuts are therefore folded, in rank order: a cut whose smaller side is nested in (or
     contains) the smaller side of a chokepoint already kept, and differs from it by at
     most max(NEST_MIN_CLUSTERS, NEST_FRACTION x the smaller of the two sides) clusters
     (and, with --bsp, by at most NEST_FRACTION of the smaller side's volume as well), is
     the same chokepoint and is folded into it. Two cuts either side of a passage's middle
     have disjoint smaller sides; they fold too when little lies between them. A cut folds
     only into a group whose best-ranked member it matches, so a group cannot chain along
     a hall. The table, the JSON and the VMF show one row per chokepoint, its best-ranked
     member, with the number of cuts folded into it.
  7. Ranking: score = smaller side x 8192 / max(area, 256), where area is the cut's total
     opening area and the smaller side is its cluster count, or with --bsp its share of the
     map's total open volume. A cut of area 8192 (a 64 x 128 doorway) scores its smaller
     side's cluster count (with --bsp: a cut that separates half the map scores 0.5); every
     doubling of the area halves the score.
  8. --compare-vmf. Every func_areaportal and func_areaportalwindow brush of the given
     VMF (the map source with its mapper areaportals; its brushes are rebuilt from their
     side planes) is matched to the cuts: the brush matches an opening when their boxes
     are within 16 units of each other on every axis and the opening's normal is parallel
     to the brush's thin direction. It prints, per brush, the best-ranked cut with such an
     opening (a folded-away member counts, and says so) or why none has, then
     "mapper areaportals matched: X of N" for the listed rows, the count over every cut
     found when some match lies beyond --top, and the listed cuts that match none. A
     mapper's areaportal in a door that is closed in game is expected to be missed: the
     portal graph sees every door as open.
  9. Budget facts: the BSP format allows 255 areas; the game allows 191 areaportals in a
     map, the mapper's own included (it keeps each client's open areaportals in 192 bits
     indexed by portal number, numbers start at 1, and its server stops on an open one
     numbered 192 or higher). An always-open areaportal still needs its func_areaportal
     entity: without one the game never opens it. The script prints how many cuts there
     are in all, how many chokepoints they fold into, and how many areaportals (distinct
     openings) and areas the listed rows would create (components of the cluster graph
     with those openings removed; area numbering and the solid area 0 are not modelled).

What it does not decide: whether the engine accepts an areaportal placed at a cut (it
needs a brush that fills the opening and touches the world on all sides, and the opening
must really split two areas in the engine's own flood), what an areaportal there would
cost or save in game (draw calls, PVS, the extra area overhead), or whether the place
suits the mapper's design (an opening found here may be open air or a window, where a
func_areaportal tied to a door would not apply). A cut is a place to look at in Hammer,
not a decision. Distances and areas are in map units; coordinates are the map's own
(Hammer's).

The brushes in --vmf-out are the portal polygons themselves, extruded half a unit each way
along their plane, so they follow the BSP's splits: one doorway shows as several brushes
in one group."""
import argparse
import colorsys
import json
import math
import os
import random
import re
import struct
import sys
import time
from bisect import bisect_right
from itertools import combinations

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)  # python -I drops it
from sliver_stats import (CONTENTS_SOLID, LUMP_LEAFS, LUMP_MODELS, LUMP_NODES,  # noqa: E402
                          LUMP_PLANES, box_cell, read_bsp, split_cell)

POINT = re.compile(r"\(([^)]*)\)")
VMF_CLASSNAME = re.compile(r'"classname"\s+"([^"]*)"')
VMF_ENTITY_ID = re.compile(r'"id"\s+"([^"]*)"')
AREAPORTAL_CLASSES = ("func_areaportal", "func_areaportalwindow")

# ---------------------------------------------------------------------------
# tolerances and limits

NORMAL_DOT_MIN = 0.9999     # two windings are parallel when |n1 . n2| is at least this (under 1 degree)
PLANE_TOL = 0.25            # units: every vertex of one winding lies this close to the other's plane
EDGE_TOL = 0.25             # units: two edges are collinear when both ends of one are this close to the other's line
EDGE_OVERLAP_MIN = 1.0      # units: shared edge length that counts as touching (a shared corner does not)
AABB_TOL = 0.5              # units: slack on the box test that picks the pairs worth the exact tests (>= the two above)
MIN_AREA = 1e-3             # square units: a smaller winding has no usable plane and stays a one-portal opening
SCORE_AREA_REF = 8192.0     # square units: a 64 x 128 doorway; its score is its smaller side's cluster count
SCORE_AREA_FLOOR = 256.0    # square units: a 16 x 16 hole; smaller openings do not score higher
MICRO_EDGE = 0.01           # units: consecutive winding points closer than this are one point in the VMF brushes
BRUSH_THICKNESS = 1.0       # units: the VMF brushes are this thick, centred on the portal's plane
MAX_AREAS = 255             # BSP format: 256 dareas_t entries, and entry 0 is "no area" (VBSP stops at 256 areas)
MAX_AREAPORTALS = 1024      # BSP format: dareaportals_t count limit (two entries per areaportal: one per area)
# The game, not the format, is the tighter limit: each client's open areaportals are a 192-bit
# array indexed by portal number (MAX_AREA_PORTAL_STATE_BYTES 24, Source SDK 2013), the numbers
# start at 1, and the server stops on an open areaportal numbered 192 or higher.
MAX_AREAPORTAL_ENTITIES = 191
PORTAL_CAP_FLOOR = 1.0      # square units: a portal smaller than this still costs this much to cut (no cut is free)
FLOW_EPS = 1e-9             # residual capacity at or under this is saturated
NEST_MIN_CLUSTERS = 4       # clusters: nested smaller sides this far apart in count are still one chokepoint
NEST_FRACTION = 0.25        # of the smaller side: sides may differ by this fraction (clusters, and volume with --bsp) and still fold
MATCH_GAP = 16.0            # units: --compare-vmf: an opening matches a mapper brush when their boxes are this close
MATCH_PARALLEL_DOT = 0.98   # --compare-vmf: and the opening's normal and the brush's thin direction agree this well
OPENINGS_SHOWN = 6          # openings printed under each cut row


class InputError(Exception):
    """A bad or unreadable input or output; the message is the one line printed."""


# ---------------------------------------------------------------------------
# vector helpers (plain tuples)


def vsub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def vdot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def vcross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def vlen(a):
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


# ---------------------------------------------------------------------------
# input


def load_prt(path):
    """(nclusters, portals) with portals a list of (c0, c1, pts); the loader shape of prt_stats.py."""
    try:
        with open(path, "r") as f:
            lines = f.read().splitlines()
    except OSError as e:
        raise InputError(f"{path}: cannot read ({e.strerror or e})")
    except UnicodeDecodeError:
        raise InputError(f"{path}: not a text portal file")
    if len(lines) < 3 or lines[0].strip() != "PRT1":
        raise InputError(f"{path}: not a PRT1 portal file")
    try:
        nclusters = int(lines[1])
        nportals = int(lines[2])
    except ValueError:
        raise InputError(f"{path}: the cluster and portal counts on lines 2 and 3 are not numbers")
    portals = []
    for lineno, line in enumerate(lines[3:], 4):
        line = line.strip()
        if not line:
            continue
        head, _, rest = line.partition("(")
        try:
            n, c0, c1 = (int(x) for x in head.split())
            pts = [tuple(float(v) for v in m.split()) for m in POINT.findall("(" + rest)]
        except ValueError:
            raise InputError(f"{path}:{lineno}: malformed portal line")
        if any(len(p) != 3 for p in pts):
            raise InputError(f"{path}:{lineno}: a point does not have three coordinates")
        if len(pts) != n or n < 3:
            raise InputError(f"{path}:{lineno}: portal has {len(pts)} points, header says {n} "
                             f"(at least 3 expected)")
        if not (0 <= c0 < nclusters and 0 <= c1 < nclusters):
            raise InputError(f"{path}:{lineno}: cluster number outside 0..{nclusters - 1}")
        portals.append((c0, c1, pts))
    if len(portals) != nportals:
        raise InputError(f"{path}: header says {nportals} portals, the file holds {len(portals)}")
    return nclusters, portals




def scan_vmf_areaportals(path, want_brushes=False):
    """The func_areaportal and func_areaportalwindow entities of a VMF, as a list of
    (classname, entity id, brushes); brushes is one list per solid of the plane point
    triples of its sides (empty unless want_brushes).

    Entities Hammer keeps inside a `hidden { }` block, and entities with no solid outside
    one, are left out: neither is an areaportal of a compiled map (VBSP stops on a
    func_areaportal that does not have exactly one brush). Only areaportal entities' planes
    are parsed, so a bad plane elsewhere in the map does not stop the run.
    """
    try:
        with open(path, "r", errors="replace") as f:
            text = f.read()
    except OSError as e:
        raise InputError(f"{path}: cannot read ({e.strerror or e})")
    found = []
    stack, pending = [], None      # open block names; the name waiting for its "{"
    cur = solid = None             # the entity [classname, id, brushes] and solid (plane list) being read
    for lineno, raw in enumerate(text.splitlines(), 1):
        s = raw.strip()
        if s == "{":
            stack.append(pending)
            if pending == "entity" and "hidden" not in stack:
                cur = ["", "", [], 0]
            elif pending == "solid" and cur is not None and stack[-2] == "entity":
                cur[3] += 1                # a solid outside any hidden block
                if want_brushes and cur[0].lower() in AREAPORTAL_CLASSES:
                    solid = []             # Hammer writes the classname before the solids
            pending = None
        elif s == "}":
            if stack:
                name = stack.pop()
                if name == "entity" and cur is not None:
                    if cur[0].lower() in AREAPORTAL_CLASSES and cur[3]:
                        found.append((cur[0].lower(), cur[1], cur[2]))
                    cur = None
                elif name == "solid" and solid is not None:
                    cur[2].append(solid)
                    solid = None
        elif s.startswith('"'):
            if cur is None or not stack:
                continue
            if stack[-1] == "entity":
                m = VMF_CLASSNAME.match(s)
                if m:
                    cur[0] = m.group(1)
                else:
                    m = VMF_ENTITY_ID.match(s)
                    if m:
                        cur[1] = m.group(1)
            elif solid is not None and s.startswith('"plane"') and stack[-1] == "side":
                solid.append(parse_plane(f"{path}:{lineno}", s))
        elif s:
            pending = s
    return found


PLANE_VALUE = re.compile(r'^"plane"\s+"\s*(\([^()]*\))\s*(\([^()]*\))\s*(\([^()]*\))\s*"$')


def parse_plane(path, line):
    """The three points of a VMF side's "plane" line; InputError unless it is exactly three
    parenthesised points of three finite numbers."""
    m = PLANE_VALUE.match(line)
    tri = None
    if m:
        try:
            tri = [tuple(float(v) for v in g.strip("()").split()) for g in m.groups()]
        except ValueError:
            tri = None
    if not tri or any(len(p) != 3 or not all(math.isfinite(v) for v in p) for p in tri):
        raise InputError(f"{path}: a side plane is not three points of three finite numbers: {line[:80]}")
    return tri


def count_vmf_areaportals(path):
    """(func_areaportal count, func_areaportalwindow count) in a VMF."""
    found = scan_vmf_areaportals(path)
    return (sum(1 for c, _, _ in found if c == "func_areaportal"),
            sum(1 for c, _, _ in found if c == "func_areaportalwindow"))


def brush_geometry(planes):
    """(mins, maxs, thin) of a convex brush given as its side planes (three points each), or None.

    The corners are the intersections of three planes that no other plane cuts off. thin is
    the unit normal, among the sides', along which the brush is narrowest: an areaportal's
    plane. The side normals' sign does not matter: they are turned to face away from the
    mean of the plane points. That mean is sure to lie inside the brush when each side's three
    points lie on its face, as Hammer writes them; a hand-edited or decompiled VMF whose
    points lie elsewhere on the plane can give a wrong box."""
    pl = []
    allpts = []
    for a, b, c in planes:
        n = vcross(vsub(b, a), vsub(c, a))
        ln = vlen(n)
        if ln < 1e-9:
            continue
        n = (n[0] / ln, n[1] / ln, n[2] / ln)
        pl.append([n, vdot(n, a)])
        allpts += [a, b, c]
    if len(pl) < 4:
        return None
    inner = tuple(sum(p[k] for p in allpts) / len(allpts) for k in range(3))
    for p in pl:
        if vdot(p[0], inner) - p[1] > 0.0:
            p[0] = (-p[0][0], -p[0][1], -p[0][2])
            p[1] = -p[1]
    verts = []
    for (ni, di), (nj, dj), (nk, dk) in combinations(pl, 3):
        cjk, cki, cij = vcross(nj, nk), vcross(nk, ni), vcross(ni, nj)
        det = vdot(ni, cjk)
        if abs(det) < 1e-6:
            continue
        x = tuple((di * cjk[a] + dj * cki[a] + dk * cij[a]) / det for a in range(3))
        if all(vdot(n, x) - d <= 0.01 for n, d in pl):
            verts.append(x)
    if not verts:
        return None
    mins = tuple(min(v[k] for v in verts) for k in range(3))
    maxs = tuple(max(v[k] for v in verts) for k in range(3))
    thin = min((n for n, _ in pl),
               key=lambda n: max(vdot(n, v) for v in verts) - min(vdot(n, v) for v in verts))
    return mins, maxs, thin


def bsp_cluster_volumes(path, nclusters):
    """A volume weight per cluster: the summed bounding-box volume of the cluster's open leaves.

    The leaves are the convex cells of the BSP's world tree, rebuilt in double by cutting
    the world box with the node planes (sliver_stats' reader and splitter, imported the way
    the scripts in this folder import each other). The bounding-box volume rather than the
    exact cell volume: it is a weight for "how much space is behind this opening", and it
    stays finite for the sliver leaves a real map is full of."""
    try:
        _, lump = read_bsp(path)
        raw_planes, _ = lump(LUMP_PLANES)
        raw_nodes, _ = lump(LUMP_NODES)
        raw_leafs, ver = lump(LUMP_LEAFS)
        raw, _ = lump(LUMP_MODELS)
    except OSError as e:
        raise InputError(f"{path}: cannot read ({e.strerror or e})")
    except SystemExit as e:      # the reader exits by itself on a bad file or a compressed lump
        msg = str(e)
        raise InputError(msg if msg.startswith(f"{path}: ") else f"{path}: {msg}")
    except struct.error as e:    # a file too short to hold its own header or lump table
        raise InputError(f"{path}: not a complete BSP ({e})")
    planes = [struct.unpack_from("<4f", raw_planes, i * 20) for i in range(len(raw_planes) // 20)]
    nodes = [struct.unpack_from("<iii", raw_nodes, i * 32) for i in range(len(raw_nodes) // 32)]
    size = 56 if ver == 0 else 32
    leafs = [struct.unpack_from("<ih", raw_leafs, i * size) for i in range(len(raw_leafs) // size)]
    if len(raw) < 40:
        raise InputError(f"{path}: the model lump is too short for the world model's head node")
    headnode = struct.unpack_from("<i", raw, 36)[0]
    weight = [0.0] * nclusters
    seen = set()
    walked = set()     # nodes visited: a corrupt file can loop
    stack = [(headnode, box_cell())]
    while stack:
        num, cell = stack.pop()
        if num < 0:
            i = -1 - num
            if i >= len(leafs):
                raise InputError(f"{path}: the world tree names leaf {i} of {len(leafs)}")
            contents, cluster = leafs[i]
            if cluster >= nclusters:
                raise InputError(f"{path}: leaf {i} is in cluster {cluster}, but the portal file "
                                 f"has {nclusters}")
            if cluster >= 0:
                seen.add(cluster)
                if not contents & CONTENTS_SOLID:
                    pts = [p for poly in cell for p in poly]
                    if pts:
                        ext = [max(p[k] for p in pts) - min(p[k] for p in pts) for k in range(3)]
                        weight[cluster] += ext[0] * ext[1] * ext[2]
            continue
        if num >= len(nodes):
            raise InputError(f"{path}: the world tree names node {num} of {len(nodes)}")
        if num in walked:
            raise InputError(f"{path}: the world tree reaches node {num} twice (not a tree)")
        walked.add(num)
        planenum, front_child, back_child = nodes[num]
        if not 0 <= planenum < len(planes):
            raise InputError(f"{path}: node {num} names plane {planenum} of {len(planes)}")
        nx, ny, nz, dist = planes[planenum]
        if not all(math.isfinite(v) for v in (nx, ny, nz, dist)):
            raise InputError(f"{path}: plane {planenum} is not finite")
        front, back = split_cell(cell, (nx, ny, nz), dist)
        stack.append((front_child, front))
        stack.append((back_child, back))
    if len(seen) != nclusters:
        raise InputError(f"{path}: the BSP's world tree holds {len(seen)} clusters, "
                         f"but the portal file has {nclusters}")
    return weight


# ---------------------------------------------------------------------------
# portal geometry


def winding_geometry(pts):
    """(area, unit normal, centroid) of a convex winding; the normal follows the point order.

    A winding with no usable plane gets area 0 and the zero normal."""
    p0 = pts[0]
    ax = ay = az = 0.0
    tris = []
    for i in range(1, len(pts) - 1):
        c = vcross(vsub(pts[i], p0), vsub(pts[i + 1], p0))
        ax += c[0]
        ay += c[1]
        az += c[2]
        tris.append((c, pts[i], pts[i + 1]))
    twice = math.sqrt(ax * ax + ay * ay + az * az)
    if 0.5 * twice < MIN_AREA:
        n = len(pts)
        return 0.0, (0.0, 0.0, 0.0), tuple(sum(p[k] for p in pts) / n for k in range(3))
    nrm = (ax / twice, ay / twice, az / twice)
    wsum = cx = cy = cz = 0.0
    for c, p1, p2 in tris:
        w = vdot(c, nrm)
        wsum += w
        cx += w * (p0[0] + p1[0] + p2[0]) / 3.0
        cy += w * (p0[1] + p1[1] + p2[1]) / 3.0
        cz += w * (p0[2] + p1[2] + p2[2]) / 3.0
    return 0.5 * twice, nrm, (cx / wsum, cy / wsum, cz / wsum)


def coplanar(na, ca, pa, nb, cb, pb):
    """Two windings (normal, centroid, points each) lie in one plane within the tolerances, either facing."""
    if abs(vdot(na, nb)) < NORMAL_DOT_MIN:
        return False
    da = vdot(na, ca)
    for p in pb:
        if abs(vdot(na, p) - da) > PLANE_TOL:
            return False
    db = vdot(nb, cb)
    for p in pa:
        if abs(vdot(nb, p) - db) > PLANE_TOL:
            return False
    return True


def share_edge(pa, pb):
    """Some edge of winding A and some edge of B are collinear and overlap by EDGE_OVERLAP_MIN or more."""
    na, nb = len(pa), len(pb)
    for i in range(na):
        a0 = pa[i]
        e = vsub(pa[(i + 1) % na], a0)
        el = vlen(e)
        if el < EDGE_OVERLAP_MIN:
            continue
        d = (e[0] / el, e[1] / el, e[2] / el)
        for j in range(nb):
            b0 = pb[j]
            b1 = pb[(j + 1) % nb]
            r0 = vsub(b0, a0)
            r1 = vsub(b1, a0)
            if vlen(vcross(r0, d)) > EDGE_TOL or vlen(vcross(r1, d)) > EDGE_TOL:
                continue
            t0 = vdot(r0, d)
            t1 = vdot(r1, d)
            if t0 > t1:
                t0, t1 = t1, t0
            if min(t1, el) - max(t0, 0.0) >= EDGE_OVERLAP_MIN:
                return True
    return False


def build_openings(portals, usable):
    """Group the usable portals into openings. Returns (openings, geometry arrays).

    openings: list of portal-index lists. The pairs worth the exact tests are found
    by a sweep along the axis where the boxes overlap least: sort by the box's low
    end, and for each portal look at the following ones until their low end is
    past its high end, keeping those whose boxes also overlap on the other two axes."""
    n = len(portals)
    area = [0.0] * n
    nrm = [(0.0, 0.0, 0.0)] * n
    ctr = [(0.0, 0.0, 0.0)] * n
    lo = [(0.0, 0.0, 0.0)] * n
    hi = [(0.0, 0.0, 0.0)] * n
    for i, (_, _, pts) in enumerate(portals):
        area[i], nrm[i], ctr[i] = winding_geometry(pts)
        lo[i] = tuple(min(p[k] for p in pts) for k in range(3))
        hi[i] = tuple(max(p[k] for p in pts) for k in range(3))
    parent = list(range(n))

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    ids = [i for i in range(n) if usable[i] and area[i] > 0.0]
    if ids:
        # sweep along the axis with the fewest overlapping box extents, so the fewest pairs are looked at
        best = None
        for axis in range(3):
            starts = sorted(lo[i][axis] for i in ids)
            work = sum(bisect_right(starts, hi[i][axis] + AABB_TOL) for i in ids)
            if best is None or work < best[0]:
                best = (work, axis)
        ax = best[1]
        ay, az = [k for k in range(3) if k != ax]
        order = sorted(ids, key=lambda i: lo[i][ax])
        lox = [lo[i][ax] for i in order]
        hix = [hi[i][ax] + AABB_TOL for i in order]
        loy = [lo[i][ay] for i in order]
        hiy = [hi[i][ay] + AABB_TOL for i in order]
        loz = [lo[i][az] for i in order]
        hiz = [hi[i][az] + AABB_TOL for i in order]
        count = len(order)
        for a in range(count):
            limit = hix[a]
            ya0, ya1, za0, za1 = loy[a], hiy[a], loz[a], hiz[a]
            i = order[a]
            for b in range(a + 1, count):
                if lox[b] > limit:
                    break
                if loy[b] > ya1 or hiy[b] < ya0 or loz[b] > za1 or hiz[b] < za0:
                    continue
                j = order[b]
                ri, rj = find(i), find(j)
                if ri == rj:
                    continue
                pi, pj = portals[i][2], portals[j][2]
                if coplanar(nrm[i], ctr[i], pi, nrm[j], ctr[j], pj) and share_edge(pi, pj):
                    parent[rj] = ri
    groups = {}
    for i in range(n):
        if usable[i]:
            groups.setdefault(find(i), []).append(i)
    openings = sorted(groups.values(), key=lambda g: g[0])
    return openings, area, nrm, ctr, lo, hi


def in_plane_span(normal, pts):
    """The longer side of the rectangle the points fill in their plane, in units.

    The rectangle's sides run along the plane's horizontal direction and the one square to it
    (for a floor, along x and y); with no plane normal it is the longest side of the points'
    own box."""
    if not any(normal):
        return max(max(p[k] for p in pts) - min(p[k] for p in pts) for k in range(3))
    up = (0.0, 0.0, 1.0) if abs(normal[2]) < 0.99 else (1.0, 0.0, 0.0)
    u = vcross(up, normal)
    ln = vlen(u)
    u = (u[0] / ln, u[1] / ln, u[2] / ln)
    v = vcross(normal, u)
    us = [vdot(u, p) for p in pts]
    vs = [vdot(v, p) for p in pts]
    return max(max(us) - min(us), max(vs) - min(vs))


def describe_opening(plist, portals, area, nrm, ctr, lo, hi):
    """Area, plane normal, centre, box and in-plane span of one opening."""
    total = sum(area[i] for i in plist)
    ref = max(plist, key=lambda i: area[i])
    nr = nrm[ref]
    sx = sy = sz = 0.0
    cx = cy = cz = 0.0
    for i in plist:
        n = nrm[i]
        sign = -1.0 if vdot(n, nr) < 0.0 else 1.0
        sx += sign * n[0] * area[i]
        sy += sign * n[1] * area[i]
        sz += sign * n[2] * area[i]
        cx += ctr[i][0] * area[i]
        cy += ctr[i][1] * area[i]
        cz += ctr[i][2] * area[i]
    ln = math.sqrt(sx * sx + sy * sy + sz * sz)
    if ln > 0.0 and total > 0.0:
        normal = (sx / ln, sy / ln, sz / ln)
        centre = (cx / total, cy / total, cz / total)
    else:
        normal = (0.0, 0.0, 0.0)
        pts = [p for i in plist for p in portals[i][2]]
        centre = tuple(sum(p[k] for p in pts) / len(pts) for k in range(3))
    big = max(range(3), key=lambda a: abs(normal[a]))
    if normal[big] < 0.0:
        normal = (-normal[0], -normal[1], -normal[2])
    mins = tuple(min(lo[i][k] for i in plist) for k in range(3))
    maxs = tuple(max(hi[i][k] for i in plist) for k in range(3))
    span = in_plane_span(normal, [p for i in plist for p in portals[i][2]])
    return {"area": total, "normal": normal, "centre": centre, "mins": mins, "maxs": maxs,
            "span": span, "portals": sorted(plist)}


# ---------------------------------------------------------------------------
# the cluster graph


def components(nclusters, portals, usable):
    """Component id per cluster of the cluster graph."""
    parent = list(range(nclusters))

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    for i, (c0, c1, _) in enumerate(portals):
        if usable[i]:
            a, b = find(c0), find(c1)
            if a != b:
                parent[b] = a
    return [find(c) for c in range(nclusters)]




# ---------------------------------------------------------------------------
# minimum cuts: max-flow and the Gomory-Hu tree


class FlowGraph:
    """An undirected graph with capacities, as arc arrays: arcs 2k and 2k + 1 are the two
    directions of edge k, each the other's reverse."""

    def __init__(self, n, edges):
        self.n = n
        self.to = []
        self.cap = []
        self.adj = [[] for _ in range(n)]
        for u, v, c in edges:
            a = len(self.to)
            self.to += (v, u)
            self.cap += (c, c)
            self.adj[u].append(a)
            self.adj[v].append(a + 1)


def min_cut(g, s, t):
    """(value, side): the maximum flow from s to t by Dinic's algorithm, and the nodes
    reachable from s once it is done, which are the source side of a minimum s-t cut (the
    smallest one)."""
    to, adj, n = g.to, g.adj, g.n
    cap = g.cap[:]
    flow = 0.0
    while True:
        level = [-1] * n
        level[s] = 0
        order = [s]
        for u in order:
            lu = level[u] + 1
            for a in adj[u]:
                if cap[a] > FLOW_EPS:
                    v = to[a]
                    if level[v] < 0:
                        level[v] = lu
                        order.append(v)
        if level[t] < 0:
            return flow, order
        # the blocking flow of this level graph: walk from s along arcs that go one level
        # deeper and still have room, augment on reaching t, retreat from dead ends
        ptr = [0] * n
        path = []
        u = s
        while True:
            if u == t:
                f = min(cap[a] for a in path)
                for a in path:
                    cap[a] -= f
                    cap[a ^ 1] += f
                flow += f
                path = []
                u = s
                continue
            au = adj[u]
            i = ptr[u]
            m = len(au)
            lv = level[u] + 1
            while i < m:
                a = au[i]
                if cap[a] > FLOW_EPS and level[to[a]] == lv:
                    break
                i += 1
            ptr[u] = i
            if i < m:
                path.append(au[i])
                u = to[au[i]]
            elif u == s:
                break
            else:
                level[u] = -1
                u = to[path.pop() ^ 1]
                ptr[u] += 1


def gomory_hu(n, edges):
    """The Gomory-Hu tree of an undirected graph by Gusfield's algorithm, one max-flow per
    node but the first of each connected component and no contraction.

    edges: (u, v, capacity) over nodes 0..n-1. Returns (parent, weight): parent[v] is the
    next node towards the root of v's component (-1 for the root, the component's lowest
    node) and weight[v] the capacity of the minimum cut between v and parent[v]. Removing
    the tree edge (v, parent[v]) splits the component into the subtree of v and the rest,
    and that split is a minimum cut for the pair (the cut-tree form of the algorithm: the
    cut found for a pair also moves the nodes it cuts off from the pair's old tree
    neighbour). The minimum cut between any two nodes of one component is the smallest
    weight on the tree path between them."""
    uf = list(range(n))

    def find(x):
        while uf[x] != x:
            uf[x] = uf[uf[x]]
            x = uf[x]
        return x

    for u, v, _ in edges:
        a, b = find(u), find(v)
        if a != b:
            uf[max(a, b)] = min(a, b)
    nodes_of = {}
    for v in range(n):
        nodes_of.setdefault(find(v), []).append(v)
    edges_of = {}
    for u, v, c in edges:
        edges_of.setdefault(find(u), []).append((u, v, c))
    parent = [-1] * n
    weight = [0.0] * n
    for comp, nodes in nodes_of.items():
        m = len(nodes)
        if m < 2:
            continue
        local = {v: i for i, v in enumerate(nodes)}
        g = FlowGraph(m, [(local[u], local[v], c) for u, v, c in edges_of[comp]])
        p = [0] * m
        fl = [0.0] * m
        for s in range(1, m):
            t = p[s]
            f, reach = min_cut(g, s, t)
            reach_set = set(reach)
            fl[s] = f
            for i in reach:
                if i != s and p[i] == t:
                    p[i] = s
            if p[t] in reach_set:
                p[s] = p[t]
                p[t] = s
                fl[s] = fl[t]
                fl[t] = f
        for i in range(1, m):
            parent[nodes[i]] = nodes[p[i]]
            weight[nodes[i]] = fl[i]
    return parent, weight


def tree_layout(parent):
    """(order, pos, end) of a forest given by parent pointers (-1 at the roots): a preorder
    in which every subtree is one run, so the subtree of v is order[pos[v]:end[v]]."""
    n = len(parent)
    kids = [[] for _ in range(n)]
    roots = []
    for v, p in enumerate(parent):
        (roots if p < 0 else kids[p]).append(v)
    order = []
    pos = [0] * n
    stack = roots[::-1]
    while stack:
        v = stack.pop()
        pos[v] = len(order)
        order.append(v)
        stack.extend(kids[v][::-1])
    size = [1] * n
    for v in reversed(order):
        if parent[v] >= 0:
            size[parent[v]] += size[v]
    return order, pos, [pos[v] + size[v] for v in range(n)]


# ---------------------------------------------------------------------------
# the graph of cuttable openings, and the cuts it holds


def contract_graph(nclusters, portals, usable, op_of, cuttable, area):
    """The flow graph: capacities between clusters, and the clusters no cut can separate.

    A portal of an uncuttable opening has infinite capacity, so the clusters it joins are
    merged into one node (a cut could never separate them). Between two nodes the capacity
    is the summed area of the portals of cuttable openings, each at least
    PORTAL_CAP_FLOOR. Returns (node_of, members, edges): node_of[cluster] its node,
    members[node] the clusters in it, edges the (u, v, capacity) list."""
    uf = list(range(nclusters))

    def find(x):
        while uf[x] != x:
            uf[x] = uf[uf[x]]
            x = uf[x]
        return x

    pair_cap = {}
    for i, (c0, c1, _) in enumerate(portals):
        if not usable[i]:
            continue
        if not cuttable[op_of[i]]:
            a, b = find(c0), find(c1)
            if a != b:
                uf[max(a, b)] = min(a, b)
        else:
            key = (c0, c1) if c0 < c1 else (c1, c0)
            pair_cap[key] = pair_cap.get(key, 0.0) + max(area[i], PORTAL_CAP_FLOOR)
    node_id = {}
    node_of = [0] * nclusters
    members = []
    for c in range(nclusters):
        r = find(c)
        if r not in node_id:
            node_id[r] = len(members)
            members.append([])
        node_of[c] = node_id[r]
        members[node_id[r]].append(c)
    merged = {}
    for (a, b), cap in pair_cap.items():
        u, v = node_of[a], node_of[b]
        if u != v:
            key = (u, v) if u < v else (v, u)
            merged[key] = merged.get(key, 0.0) + cap
    return node_of, members, sorted((u, v, c) for (u, v), c in merged.items())


class CutTree:
    """A Gomory-Hu tree of the flow graph with what its cuts need: for every tree edge (v, parent[v])
    the cluster count and volume of the subtree of v and of the rest of the component."""

    def __init__(self, parent, weight, members, cluster_vol):
        n = len(parent)
        self.parent, self.weight, self.members = parent, weight, members
        self.order, self.pos, self.end = tree_layout(parent)
        self.top = [0] * n                  # the root of each node's component
        for v in self.order:
            self.top[v] = v if parent[v] < 0 else self.top[parent[v]]
        self.scnt = [len(members[v]) for v in range(n)]
        self.svol = [sum(cluster_vol[c] for c in members[v]) for v in range(n)] if cluster_vol else None
        for v in reversed(self.order):
            p = parent[v]
            if p >= 0:
                self.scnt[p] += self.scnt[v]
                if self.svol:
                    self.svol[p] += self.svol[v]

    def edges(self):
        return [v for v in self.order if self.parent[v] >= 0]

    def small_side(self, v):
        """Clusters in the smaller side of the split at tree edge v."""
        return min(self.scnt[v], self.scnt[self.top[v]] - self.scnt[v])

    def separates(self, v, a, b):
        """The split at tree edge v puts nodes a and b (of one component) on different sides."""
        lo, hi = self.pos[v], self.end[v]
        return (lo <= self.pos[a] < hi) != (lo <= self.pos[b] < hi)

    def cuts(self, total_vol, adj, op_of, op_area, portal_cap, min_side, min_volume, max_openings):
        """Every tree edge as a cut: the smaller side of its split against the rest of its
        component. Returns (cuts, stats): the cuts that pass the filters (a dict each: ops, the
        sorted indices of the openings the cut crosses; side_a and side_b, the cluster counts of
        the smaller and larger side; set, the smaller side's clusters; cid, its component; vol
        and volb, the volumes of the two sides or None; cap, the cut's capacity; area, the total
        area of its openings) and stats, how many tree edges each filter dropped (side, volume,
        openings) and how many cuts' capacity differed from their tree weight
        (capacity_mismatch, always 0 unless something is wrong).

        A cut crosses an opening when some portal of the opening joins the two sides; the
        areaportal that closes the cut has to fill the whole opening, so the cut's area is the
        openings' whole area. That is at least its capacity whenever each crossed portal is at
        least PORTAL_CAP_FLOOR square units (a smaller sliver counts as the floor in the
        capacity but its own area here)."""
        order, pos, end, top = self.order, self.pos, self.end, self.top
        scnt, svol, members = self.scnt, self.svol, self.members
        stats = {"side": 0, "volume": 0, "openings": 0, "capacity_mismatch": 0}
        cuts = []
        for v in self.edges():
            r = top[v]
            total = scnt[r]
            sub = scnt[v]
            if min(sub, total - sub) < min_side:
                stats["side"] += 1
                continue
            if svol and min_volume and min(svol[v], svol[r] - svol[v]) / total_vol < min_volume:
                stats["volume"] += 1
                continue
            if sub <= total - sub:
                nodes = order[pos[v]:end[v]]
                side_a, side_vol = sub, (svol[v] if svol else None)
            else:
                nodes = order[pos[r]:pos[v]] + order[end[v]:end[r]]
                side_a, side_vol = total - sub, (svol[r] - svol[v] if svol else None)
            side = frozenset(c for u in nodes for c in members[u])
            crossing = [pi for c in side for d, pi in adj[c] if d not in side]
            ops = sorted({op_of[pi] for pi in crossing})
            if len(ops) > max_openings:
                stats["openings"] += 1
                continue
            cap = sum(portal_cap[pi] for pi in crossing)
            if abs(cap - self.weight[v]) > 1e-6 * max(1.0, self.weight[v]):
                stats["capacity_mismatch"] += 1
            cuts.append({"ops": tuple(ops), "side_a": side_a, "side_b": total - side_a, "set": side,
                         "cid": r, "vol": side_vol, "volb": svol[r] - side_vol if svol else None,
                         "cap": cap, "area": sum(op_area[k] for k in ops)})
        return cuts, stats


def score_of(side, area):
    return side * SCORE_AREA_REF / max(area, SCORE_AREA_FLOOR)


# ---------------------------------------------------------------------------
# folding the cuts of one chokepoint


def same_chokepoint(a, b, weight):
    """True when two candidates are one chokepoint: little lies between the two cuts.

    Two ways. Nested: one smaller side contains the other, and what lies between is their
    difference (two doorways that cut off different rooms never nest). Or opposite: the
    two smaller sides are disjoint ends of one passage, as for two cuts either side of a
    tunnel's middle, and what lies between is the larger side of one minus the smaller
    side of the other (two doorways into different rooms off one hall have the whole hall
    between them, so they stay apart). Little: at most max(NEST_MIN_CLUSTERS,
    NEST_FRACTION x the smaller count) clusters and, when volume weights are given, at
    most NEST_FRACTION x the smaller of the two volumes.

    The counts are compared before the sets: on a map that is one long chain every pair of
    candidates gets here."""
    ca, cb = a["set"], b["set"]
    la, lb = len(ca), len(cb)
    tol = max(NEST_MIN_CLUSTERS, NEST_FRACTION * min(la, lb))
    if abs(la - lb) <= tol and (ca <= cb or cb <= ca):
        between_vol = abs(a["vol"] - b["vol"]) if weight is not None else 0.0
    elif a["cid"] == b["cid"] and a["side_b"] - lb <= tol and ca.isdisjoint(cb):
        between_vol = a["volb"] - b["vol"] if weight is not None else 0.0
    else:
        return False
    if weight is not None and between_vol > NEST_FRACTION * min(a["vol"], b["vol"]):
        return False
    return True


def collapse_groups(ranked, weight):
    """Fold the nested cuts of one chokepoint together, in rank order. Returns a list of
    groups whose first member is the best-ranked candidate, the one the table shows.

    A candidate joins a group when it is the same chokepoint as the group's HEAD, its
    best-ranked member, so a group reaches no further than the tolerance from the row the
    table shows. Matching any member instead would chain: every cross-section of a long
    hall is a cut one cluster from the next, and a hall with a room at each end became one
    row that listed neither doorway. The price is that a long uniform passage comes out as
    a few rows, one about every quarter change in what it separates, not as one."""
    groups = []
    for cand in ranked:
        for g in groups:
            if same_chokepoint(cand, g[0], weight):
                g.append(cand)
                break
        else:
            groups.append([cand])
    return groups


# ---------------------------------------------------------------------------
# output


def unneg(x, nd):
    """x rounded to nd places, with a negative zero turned into zero."""
    return round(x, nd) + 0.0


def fmt3(v, nd=1):
    return "(" + ", ".join(f"{unneg(x, nd):.{nd}f}" for x in v) + ")"


def box_size(o):
    return tuple(o["maxs"][k] - o["mins"][k] for k in range(3))


def fmt_score(v, total_vol):
    # with volume weights the score is a share times 8192 over an area in the millions:
    # two decimals would round every row to 0.00
    return f"{v:>8.3g}" if total_vol is not None else f"{v:>8.2f}"




def print_cuts(rows, total, chokepoints, collapsed, total_vol):
    both = f"{total} in all, {chokepoints} chokepoints" if collapsed else f"{total} in all"
    print(f"\nCuts that separate two regions: {both}, top {len(rows)} listed")
    if not rows:
        return
    head = f"{'rank':>4} {'score':>8} {'area':>10} {'opn':>3}  {'centre':<24} {'clusters a / b':<15}"
    if total_vol is not None:
        head += f" {'vol a / b':<15}"
    if collapsed:
        head += f" {'folded':>6}"
    print(head)
    for r in rows:
        c = r["cut"]
        line = (f"{r['rank']:>4} {fmt_score(r['score'], total_vol)} {c['area']:>10.1f} {len(r['openings']):>3}  "
                f"{fmt3(r['centre']):<24} {str(c['side_a']) + ' / ' + str(c['side_b']):<15}")
        if total_vol is not None:
            line += f" {100.0 * c['vol'] / total_vol:.1f}% / {100.0 * c['volb'] / total_vol:.1f}%".ljust(16)
        if collapsed:
            line += f" {len(r['group']) - 1:>6}"
        print(line.rstrip())
        for o in r["openings"][:OPENINGS_SHOWN]:
            print(f"{'':>15}area {o['area']:>9.1f}  prts {len(o['portals']):>3}  size {fmt3(box_size(o)):<24} "
                  f"at {fmt3(o['centre'])}")
        if len(r["openings"]) > OPENINGS_SHOWN:
            print(f"{'':>15}... and {len(r['openings']) - OPENINGS_SHOWN} more openings")


def opening_json(o):
    return {"area": round(o["area"], 3), "portals": o["portals"], "span": round(o["span"], 3),
            "cuttable": o["cuttable"],
            "normal": [round(x, 4) for x in o["normal"]],
            "centre": [round(x, 3) for x in o["centre"]],
            "mins": [round(x, 3) for x in o["mins"]], "maxs": [round(x, 3) for x in o["maxs"]]}


# ---------------------------------------------------------------------------
# --compare-vmf: where the mapper put areaportals, against the cuts


def box_gap_ok(amins, amaxs, bmins, bmaxs, gap):
    return all(amins[k] - gap <= bmaxs[k] and bmins[k] - gap <= amaxs[k] for k in range(3))


def compare_mapper(found, descs, rows_of_op, best_side, min_side, min_volume=0.0):
    """Match every mapper areaportal brush (found: scan_vmf_areaportals' result for the VMF)
    against the openings of the cuts.

    A brush matches an opening when their boxes are within MATCH_GAP units of each other
    on every axis and the opening's normal is parallel (|dot| at least MATCH_PARALLEL_DOT)
    to the brush's thin direction. rows_of_op maps an opening to the chokepoint rows (rank,
    folded away or not) whose cuts hold it. Returns a list with one dict per brush: entity
    class and id, box, the best rank that matched (None when none), whether that row holds
    the opening only as a folded member, and, when unmatched, the reason. best_side(k) is
    the most clusters the smaller side of any tree cut through opening k holds."""
    out = []
    for cls, eid, solids in found:
        for planes in solids:
            geo = brush_geometry(planes)
            entry = {"class": cls, "id": eid, "rank": None, "nested": False, "rows": [], "why": ""}
            if geo is None:
                entry["why"] = "the brush's geometry could not be rebuilt"
                out.append(entry)
                continue
            mins, maxs, thin = geo
            entry.update(mins=mins, maxs=maxs, thin=thin)
            near = [k for k, d in enumerate(descs)
                    if any(d["normal"]) and abs(vdot(d["normal"], thin)) >= MATCH_PARALLEL_DOT
                    and box_gap_ok(d["mins"], d["maxs"], mins, maxs, MATCH_GAP)]
            hits = {}
            for k in near:
                for rank, nested in rows_of_op.get(k, ()):
                    hits[rank] = hits.get(rank, True) and nested
            entry["rows"] = sorted(hits)
            if hits:
                entry["rank"] = min(hits)
                entry["nested"] = hits[entry["rank"]]
            elif not near:
                entry["why"] = "no portal within 16 units, plane parallel"
            elif not any(descs[k]["cuttable"] for k in near):
                entry["why"] = "only uncuttable openings near (" + ", ".join(
                    f"span {descs[k]['span']:.0f} area {descs[k]['area']:.0f}" for k in near[:3]) + ")"
            elif all(descs[k]["merged"] for k in near if descs[k]["cuttable"]):
                entry["why"] = "cuttable, but uncuttable openings elsewhere join the clusters on both sides"
            else:
                best = max(best_side(k) for k in near if descs[k]["cuttable"] and not descs[k]["merged"])
                entry["why"] = (f"its best cut has a smaller side of {best} clusters (--min-side {min_side})"
                                if best < min_side else
                                "its cuts cross too many openings (--max-openings)"
                                + (" or fall under --min-volume" if min_volume > 0 else ""))
            out.append(entry)
    return out


def print_compare(path, entries, listed_count, ranks_listed):
    n = len(entries)
    print(f"\nMapper areaportals in {path}: {n} brushes")
    for e in entries:
        what = f"{e['class'][5:]:<16} id {e['id']:>6}"
        if "mins" in e:
            size = tuple(e["maxs"][k] - e["mins"][k] for k in range(3))
            where = f"at {fmt3(tuple(0.5 * (e['mins'][k] + e['maxs'][k]) for k in range(3)), 0)} size {fmt3(size, 0)}"
        else:
            where = ""
        if e["rank"] is None:
            verdict = "no cut: " + e["why"]
        elif e["rank"] > listed_count:
            verdict = f"cut rank {e['rank']} (not listed: beyond --top {listed_count})"
        else:
            verdict = f"cut rank {e['rank']}" + (" (folded member)" if e["nested"] else "")
        print(f"  {what} {where:<44} {verdict}")
    listed = sum(1 for e in entries if e["rank"] is not None and e["rank"] <= listed_count)
    anyrank = sum(1 for e in entries if e["rank"] is not None)
    print(f"mapper areaportals matched: {listed} of {n}")
    if anyrank != listed:
        print(f"  matched by some cut beyond --top {listed_count}: {anyrank} of {n}")
    hit_rows = {r for e in entries for r in e["rows"]}
    miss = [r for r in ranks_listed if r not in hit_rows]
    print(f"listed cuts that match no mapper areaportal: "
          + (", ".join(str(r) for r in miss) if miss else "none")
          + f" ({len(ranks_listed) - len(miss)} of {len(ranks_listed)} listed cuts match one)")
    return listed, anyrank



# ---------------------------------------------------------------------------
# the VMF of candidate brushes


def num(v):
    s = f"{v:.4f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def pstr(p):
    return f"({num(p[0])} {num(p[1])} {num(p[2])})"


def largest_triangle(poly):
    """Indices i < j < k (so the winding sense is kept) of three points that span a large triangle.

    Not the largest one, which costs a cubic search on a long winding: the point farthest
    from the first, then the point farthest from the line through those two. That is one
    pass each, and it is never three points on a line unless the whole winding is.
    """
    n = len(poly)
    j = max(range(1, n), key=lambda q: vlen(vsub(poly[q], poly[0])))
    edge = vsub(poly[j], poly[0])
    k = max((q for q in range(1, n) if q != j),
            key=lambda q: vlen(vcross(edge, vsub(poly[q], poly[0]))))
    return tuple(sorted((0, j, k)))


def side_lines(poly, sid):
    """One VMF side for a polygon given counter-clockwise seen from outside.

    Hammer takes the outward normal as (p0 - p1) x (p2 - p1) of the three plane
    points, so the points go in clockwise order seen from outside."""
    i, j, k = largest_triangle(poly)
    p0, p1, p2 = poly[k], poly[j], poly[i]
    return [
        "\t\tside", "\t\t{",
        f'\t\t\t"id" "{sid}"',
        f'\t\t\t"plane" "{pstr(p0)} {pstr(p1)} {pstr(p2)}"',
        '\t\t\t"material" "tools/toolsareaportal"',
        '\t\t\t"uaxis" "[1 0 0 0] 0.25"',
        '\t\t\t"vaxis" "[0 -1 0 0] 0.25"',
        '\t\t\t"rotation" "0"',
        '\t\t\t"lightmapscale" "16"',
        '\t\t\t"smoothing_groups" "0"',
        "\t\t}",
    ]


def portal_brush(pts, normal, solid_id, next_id, editor):
    """Lines of one solid: the winding extruded half a thickness each way along its normal.

    The winding is counter-clockwise seen from the side its normal points to, so the
    top face keeps the order, the bottom face reverses it, and the side face over edge
    i is (B_i, B_i+1, T_i+1, T_i). Returns (lines, next free id) or None when the
    winding has fewer than three distinct points."""
    ded = []
    for p in pts:
        if not ded or vlen(vsub(p, ded[-1])) >= MICRO_EDGE:
            ded.append(p)
    while len(ded) > 1 and vlen(vsub(ded[0], ded[-1])) < MICRO_EDGE:
        ded.pop()
    if len(ded) < 3:
        return None
    h = 0.5 * BRUSH_THICKNESS
    top = [(p[0] + h * normal[0], p[1] + h * normal[1], p[2] + h * normal[2]) for p in ded]
    bot = [(p[0] - h * normal[0], p[1] - h * normal[1], p[2] - h * normal[2]) for p in ded]
    faces = [top, bot[::-1]]
    n = len(ded)
    for i in range(n):
        j = (i + 1) % n
        faces.append([bot[i], bot[j], top[j], top[i]])
    lines = ["\tsolid", "\t{", f'\t\t"id" "{solid_id}"']
    for poly in faces:
        lines += side_lines(poly, next_id)
        next_id += 1
    lines += ["\t\teditor", "\t\t{"] + [f'\t\t\t{e}' for e in editor] + ["\t\t}", "\t}"]
    return lines, next_id


def write_vmf(path, labelled, portals, nrm, area):
    """labelled: list of (label, [portal indices]); one group and one visgroup each."""
    nid = 2
    group_ids = []
    for _ in labelled:
        group_ids.append(nid)
        nid += 1
    out = ["versioninfo", "{", '\t"editorversion" "400"', '\t"editorbuild" "8870"',
           '\t"mapversion" "1"', '\t"formatversion" "100"', '\t"prefab" "0"', "}",
           "visgroups", "{"]
    colors = []
    for v, (label, _) in enumerate(labelled):
        r, g, b = colorsys.hsv_to_rgb((v * 0.61803398875) % 1.0, 0.75, 0.95)
        colors.append(f"{int(r * 255)} {int(g * 255)} {int(b * 255)}")
        out += ["\tvisgroup", "\t{", f'\t\t"name" "areaportal {label}"', f'\t\t"visgroupid" "{v + 1}"',
                f'\t\t"color" "{colors[v]}"', "\t}"]
    out += ["}", "world", "{", '\t"id" "1"', '\t"mapversion" "1"', '\t"classname" "worldspawn"']
    group_blocks = []
    for v, (label, plist) in enumerate(labelled):
        editor = [f'"color" "{colors[v]}"', f'"groupid" "{group_ids[v]}"', f'"visgroupid" "{v + 1}"',
                  '"visgroupshown" "1"', '"visgroupautoshown" "1"']
        for i in plist:
            if area[i] <= 0.0:
                continue
            made = portal_brush(portals[i][2], nrm[i], nid, nid + 1, editor)
            if made is None:
                continue
            lines, nid = made
            out += lines
        group_blocks.append(["\tgroup", "\t{", f'\t\t"id" "{group_ids[v]}"', "\t\teditor", "\t\t{",
                             f'\t\t\t"color" "{colors[v]}"', f'\t\t\t"visgroupid" "{v + 1}"',
                             '\t\t\t"visgroupshown" "1"', '\t\t\t"visgroupautoshown" "1"', "\t\t}", "\t}"])
    for gb in group_blocks:
        out += gb
    out += ["}"]
    try:
        with open(path, "w") as f:
            f.write("\n".join(out) + "\n")
    except OSError as e:
        raise InputError(f"{path}: cannot write ({e.strerror or e})")


# ---------------------------------------------------------------------------


def positive_int(text):
    v = int(text)
    if v < 1:
        raise argparse.ArgumentTypeError("must be at least 1")
    return v


def non_negative_int(text):
    v = int(text)
    if v < 0:
        raise argparse.ArgumentTypeError("must be 0 or more")
    return v


def positive_float(text):
    v = float(text)
    if not v > 0.0:
        raise argparse.ArgumentTypeError("must be above 0")
    return v


def unit_float(text):
    v = float(text)
    if not 0.0 <= v <= 1.0:
        raise argparse.ArgumentTypeError("must be a share between 0 and 1")
    return v




# ---------------------------------------------------------------------------
# --selftest: the flow and the tree against brute force


def brute_cut(n, edges, s, t):
    """The minimum s-t cut of a small graph by trying every node subset that holds s and not t."""
    best = None
    for mask in range(1 << n):
        if not (mask >> s) & 1 or (mask >> t) & 1:
            continue
        val = sum(c for u, v, c in edges if ((mask >> u) & 1) != ((mask >> v) & 1))
        if best is None or val < best:
            best = val
    return best


def selftest(graphs=1000, seed=97):
    """Random small graphs, integer and float capacities, ties and disconnected ones included:
    min_cut against the brute-force minimum cut of every pair, with its side checked to be a
    cut of that value; gomory_hu's path minimum against the brute force of every pair of a
    component, and every tree edge's own split to be a cut of its weight. Returns the number
    of failures, printing the first few."""
    rng = random.Random(seed)
    bad = 0

    def fail(msg):
        nonlocal bad
        bad += 1
        if bad <= 5:
            print(f"selftest FAIL: {msg}")

    for gi in range(graphs):
        n = rng.randint(2, 9)
        scale = 1.0 if gi % 2 == 0 else 0.37       # integers, then floats
        top = rng.choice((2, 3, 9))                # small capacities make many ties
        edges = []
        for u in range(n):
            for v in range(u + 1, n):
                if rng.random() < rng.choice((0.25, 0.5, 0.8)):
                    edges.append((u, v, rng.randint(1, top) * scale))
        tol = 1e-9
        g = FlowGraph(n, edges)
        for s in range(n):
            for t in range(s + 1, n):
                want = brute_cut(n, edges, s, t)
                val, side = min_cut(g, s, t)
                sset = set(side)
                got = sum(c for u, v, c in edges if (u in sset) != (v in sset))
                if abs(val - want) > tol or abs(got - want) > tol or s not in sset or t in sset:
                    fail(f"graph {gi}: min_cut({s}, {t}) = {val}, its side cuts {got}, brute force {want}")
        parent, weight = gomory_hu(n, edges)
        cyclic = False
        for v in range(n):
            x, steps = v, 0
            while parent[x] >= 0 and steps <= n:
                x = parent[x]
                steps += 1
            cyclic = cyclic or parent[x] >= 0
        if cyclic:
            fail(f"graph {gi}: gomory_hu's parent pointers contain a cycle")
            continue
        kids = [[] for _ in range(n)]
        for v in range(n):
            if parent[v] >= 0:
                kids[parent[v]].append(v)

        def subtree(v):
            out, stack = set(), [v]
            while stack:
                x = stack.pop()
                out.add(x)
                stack.extend(kids[x])
            return out

        for v in range(n):
            if parent[v] < 0:
                continue
            sub = subtree(v)
            cut = sum(c for u, w, c in edges if (u in sub) != (w in sub))
            want = brute_cut(n, edges, v, parent[v])
            if abs(cut - weight[v]) > tol or abs(weight[v] - want) > tol:
                fail(f"graph {gi}: tree edge ({v}, {parent[v]}): weight {weight[v]}, its split cuts {cut}, "
                     f"brute force {want}")
        depth = []
        for v in range(n):
            d, x = 0, v
            while parent[x] >= 0:
                x = parent[x]
                d += 1
            depth.append((d, x))               # depth and root: the component
        for s in range(n):
            for t in range(s + 1, n):
                want = brute_cut(n, edges, s, t)
                if depth[s][1] != depth[t][1]:
                    got = 0.0
                else:
                    a, b, got = s, t, None
                    while a != b:              # climb the deeper one; the path minimum
                        if depth[a][0] < depth[b][0]:
                            a, b = b, a
                        got = weight[a] if got is None else min(got, weight[a])
                        a = parent[a]
                if got is None or abs(got - want) > tol:
                    fail(f"graph {gi}: tree path minimum for ({s}, {t}) is {got}, brute force {want}")
    print(f"selftest: {graphs} random graphs, {bad} failures")
    return bad


# ---------------------------------------------------------------------------


def run(args):
    t_start = time.time()
    nclusters, portals = load_prt(args.prt)
    vmf_counts = count_vmf_areaportals(args.vmf) if args.vmf else None
    mapper_found = scan_vmf_areaportals(args.compare_vmf, want_brushes=True) if args.compare_vmf else None
    if args.min_volume and not args.bsp:
        raise InputError("--min-volume needs --bsp: without a BSP the sides are counted in clusters")

    cluster_vol = None
    total_vol = None
    if args.bsp:
        cluster_vol = bsp_cluster_volumes(args.bsp, nclusters)
        total_vol = sum(cluster_vol)
        if total_vol <= 0.0:
            raise InputError(f"{args.bsp}: the open leaves of the world tree have no volume")

    usable = [c0 != c1 for c0, c1, _ in portals]
    openings, area, nrm, ctr, lo, hi = build_openings(portals, usable)
    op_of = [-1] * len(portals)
    for k, plist in enumerate(openings):
        for i in plist:
            op_of[i] = k
    descs = [describe_opening(plist, portals, area, nrm, ctr, lo, hi) for plist in openings]
    for d in descs:
        d["cuttable"] = d["span"] <= args.max_opening_span and d["area"] <= args.max_opening_area
    op_area = [d["area"] for d in descs]
    adj = [[] for _ in range(nclusters)]
    for i, (c0, c1, _) in enumerate(portals):
        if usable[i]:
            adj[c0].append((c1, i))
            adj[c1].append((c0, i))
    comp = components(nclusters, portals, usable)
    in_graph = [bool(adj[c]) for c in range(nclusters)]
    areas_now = len({comp[c] for c in range(nclusters) if in_graph[c]})
    uncuttable = sum(1 for d in descs if not d["cuttable"])

    print(f"{args.prt}")
    print(f"clusters {nclusters}  portals {len(portals)}  openings {len(openings)} "
          f"({uncuttable} uncuttable: span over {args.max_opening_span:g} or area over "
          f"{args.max_opening_area:g})  portal-graph components {areas_now}")
    if cluster_vol is not None:
        print(f"BSP {args.bsp}: the clusters hold {total_vol:,.0f} cubic units of open leaf boxes")
        if areas_now > 1 or not all(in_graph):
            print("  volume shares are of the whole map: a row's two shares fall short of 100% by "
                  "what the clusters outside its portal-graph component hold")

    # the flow graph and its Gomory-Hu tree
    t0 = time.time()
    node_of, members, edges = contract_graph(nclusters, portals, usable, op_of,
                                             [d["cuttable"] for d in descs], area)
    parent, weight = gomory_hu(len(members), edges)
    tree = CutTree(parent, weight, members, cluster_vol)
    t_tree = time.time() - t0
    print(f"flow graph: {len(members)} nodes after merging the clusters that uncuttable openings join, "
          f"{len(edges)} edges; Gomory-Hu tree {t_tree:.1f} s")

    portal_cap = [max(a, PORTAL_CAP_FLOOR) for a in area]
    cuts, stats = tree.cuts(total_vol, adj, op_of, op_area, portal_cap, args.min_side, args.min_volume,
                            args.max_openings)

    def measure(c):
        # what the score calls "the smaller side": the cluster count of the side with fewer
        # clusters, or with --bsp the share of the map's open volume of the side with less
        # volume (not always the same side)
        return min(c["vol"], c["volb"]) / total_vol if cluster_vol is not None else c["side_a"]

    cuts.sort(key=lambda c: (-score_of(measure(c), c["area"]), c["area"], c["ops"]))
    ranked, seen = [], set()
    for c in cuts:
        if c["ops"] not in seen:     # the same openings from two tree edges: one cut
            seen.add(c["ops"])
            ranked.append(c)
    print(f"tree edges {sum(1 for p in parent if p >= 0)}: dropped {stats['side']} with a side under "
          f"--min-side {args.min_side}" + (f", {stats['volume']} under --min-volume {args.min_volume:g}"
                                           if args.min_volume else "")
          + f", {stats['openings']} with more than --max-openings {args.max_openings} openings; "
          f"{len(cuts) - len(ranked)} repeat an opening set; {len(ranked)} cuts left")
    if stats["capacity_mismatch"]:
        print(f"  WARNING: {stats['capacity_mismatch']} cuts whose portal areas differ from the tree's weight")

    collapsed = not args.no_collapse
    groups = collapse_groups(ranked, cluster_vol) if collapsed else [[c] for c in ranked]
    rows = []
    for r, g in enumerate(groups[:args.top], 1):
        best = g[0]
        ods = [descs[k] for k in best["ops"]]
        tot = sum(o["area"] for o in ods)
        centre = tuple(sum(o["area"] * o["centre"][a] for o in ods) / tot for a in range(3)) if tot > 0 \
            else ods[0]["centre"]
        rows.append({"rank": r, "score": score_of(measure(best), best["area"]), "cut": best,
                     "openings": ods, "centre": centre, "group": g})
    print_cuts(rows, len(ranked), len(groups), collapsed, total_vol)

    # budget facts
    # Everything listed above counts: each opening is an areaportal, and a folded cut is
    # another place for the same areaportal, not an extra one.
    listed = {k for r in rows for k in r["cut"]["ops"]}
    after = components(nclusters, portals, [usable[i] and op_of[i] not in listed for i in range(len(portals))])
    areas_after = len({after[c] for c in range(nclusters) if in_graph[c]})
    print("\nBudget: the BSP format allows "
          f"{MAX_AREAS} areas; the game allows {MAX_AREAPORTAL_ENTITIES} areaportals in a map, the mapper's own included.")
    print(f"  cuts in all: {len(ranked)}" + (f" in {len(groups)} chokepoints" if collapsed else ""))
    print(f"  listed above: {len(rows)} cuts; together they would use {len(listed)} of "
          f"{MAX_AREAPORTAL_ENTITIES} areaportals"
          + (" (the map's own not counted: give --vmf)" if vmf_counts is None else "")
          + ("  -- OVER THE GAME'S LIMIT" if len(listed) > MAX_AREAPORTAL_ENTITIES else "")
          + f" and cut the map into {areas_after} areas (now {areas_now}) of {MAX_AREAS}"
          + ("  -- OVER THE AREA LIMIT" if areas_after > MAX_AREAS else ""))

    # the mapper's own areaportals
    stands_down = False
    if vmf_counts is not None:
        ap, apw = vmf_counts
        stands_down = ap + apw > 0
        print(f"\nThe map source has {ap} func_areaportal and {apw} func_areaportalwindow entities.")
        if ap + apw + len(listed) > MAX_AREAPORTAL_ENTITIES:
            print(f"With the {len(listed)} listed above that is {ap + apw + len(listed)}: "
                  f"over the game's limit of {MAX_AREAPORTAL_ENTITIES}.")
        if stands_down:
            print("A generator would stand down on this map: the mapper's own areaportals win. "
                  "The cuts above are still listed.")

    compare = None
    if args.compare_vmf:
        rows_of_op = {}
        for rank, g in enumerate(groups, 1):
            for mi, m in enumerate(g):
                for k in m["ops"]:
                    rows_of_op.setdefault(k, []).append((rank, mi > 0))
        for d in descs:      # no cut can cross an opening whose clusters other uncuttable openings join
            d["merged"] = all(node_of[portals[i][0]] == node_of[portals[i][1]] for i in d["portals"])

        def best_side(k):
            pairs = [(node_of[portals[i][0]], node_of[portals[i][1]]) for i in descs[k]["portals"]]
            return max([tree.small_side(v) for v in tree.edges()
                        if any(tree.separates(v, a, b) for a, b in pairs)], default=0)

        entries = compare_mapper(mapper_found, descs, rows_of_op, best_side, args.min_side, args.min_volume)
        listed_n, any_n = print_compare(args.compare_vmf, entries, len(rows), [r["rank"] for r in rows])
        compare = {"path": args.compare_vmf, "mapper_brushes": len(entries), "matched_listed": listed_n,
                   "matched_any": any_n, "entries": entries}

    if args.json:
        data = {"clusters": nclusters, "portals": len(portals), "openings": len(openings),
                "openings_uncuttable": uncuttable, "flow_nodes": len(members), "flow_edges": len(edges),
                "cuts_total": len(ranked), "chokepoints_total": len(groups), "collapsed": collapsed,
                "budget": {"area_limit": MAX_AREAS, "areaportal_limit": MAX_AREAPORTAL_ENTITIES,
                           "areaportal_lump_entries": MAX_AREAPORTALS, "areaportals_listed": len(listed),
                           "areas_now": areas_now, "areas_after_top": areas_after,
                           "top_count": len(rows)},
                "min_side": args.min_side, "max_opening_span": args.max_opening_span,
                "max_opening_area": args.max_opening_area, "max_openings": args.max_openings,
                "seconds": {"gomory_hu": round(t_tree, 2), "total": round(time.time() - t_start, 2)},
                "candidates": []}
        if cluster_vol is not None:
            data["bsp"] = {"path": args.bsp, "total_volume": round(total_vol, 1),
                           "min_volume": args.min_volume}
        if vmf_counts is not None:
            data["vmf"] = {"func_areaportal": vmf_counts[0], "func_areaportalwindow": vmf_counts[1],
                           "generator_stands_down": stands_down}
        if compare is not None:
            data["compare_vmf"] = {k: v for k, v in compare.items() if k != "entries"}
            data["compare_vmf"]["entries"] = [
                {k: ([round(x, 3) for x in v] if k in ("mins", "maxs", "thin") else v)
                 for k, v in e.items()} for e in compare["entries"]]
        for r in rows:
            c = r["cut"]
            entry = {"rank": r["rank"], "score": float(f"{r['score']:.6g}"), "area": round(c["area"], 3),
                     "capacity": round(c["cap"], 3), "centre": [round(x, 3) for x in r["centre"]],
                     "openings": [opening_json(o) for o in r["openings"]],
                     "side_a": c["side_a"], "side_b": c["side_b"],
                     "nested": [{"openings": [sorted(openings[k]) for k in m["ops"]],
                                 "side_a": m["side_a"], "side_b": m["side_b"]} for m in r["group"][1:]]}
            if cluster_vol is not None:
                entry["side_a_volume"] = round(c["vol"], 1)
                entry["side_b_volume"] = round(c["volb"], 1)
                entry["side_a_share"] = round(c["vol"] / total_vol, 6)
                entry["side_b_share"] = round(c["volb"] / total_vol, 6)
            data["candidates"].append(entry)
        try:
            with open(args.json, "w") as f:
                json.dump(data, f, indent=1)
        except OSError as e:
            raise InputError(f"{args.json}: cannot write ({e.strerror or e})")

    if args.vmf_out:
        labelled = [(f"cut {r['rank']}", sorted(i for o in r["openings"] for i in o["portals"])) for r in rows]
        write_vmf(args.vmf_out, labelled, portals, nrm, area)
        print(f"\nwrote {len(labelled)} cut groups to {args.vmf_out}")
    print(f"total {time.time() - t_start:.1f} s")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("prt", nargs="?", help="the map's PRT1 portal file")
    ap.add_argument("--selftest", action="store_true",
                    help="check the max-flow and the Gomory-Hu tree against brute force on random graphs, then exit")
    ap.add_argument("--vmf", help="the map source, to count the mapper's own areaportal entities")
    ap.add_argument("--compare-vmf", help="the map source with the mapper's areaportals: which of them a "
                                          "listed cut has an opening at")
    ap.add_argument("--min-side", type=positive_int, default=8,
                    help="clusters each of the two separated regions must hold (default 8)")
    ap.add_argument("--max-opening-span", type=positive_float, default=512.0,
                    help="longest side, in units, of an opening's box in its plane that can still be "
                         "cut; larger ones are uncuttable (default 512)")
    ap.add_argument("--max-opening-area", type=positive_float, default=65536.0,
                    help="largest area, in square units, of an opening that can still be cut (default 65536)")
    ap.add_argument("--max-openings", type=positive_int, default=8,
                    help="most openings one cut may cross (default 8)")
    ap.add_argument("--top", type=non_negative_int, default=40,
                    help="chokepoints to list (cuts, with --no-collapse; default 40)")
    ap.add_argument("--bsp", help="the compiled map, to weight the clusters by open-leaf volume "
                                  "(sides as volume shares, score on the smaller side's share)")
    ap.add_argument("--min-volume", type=unit_float, default=0.0,
                    help="drop cuts whose smaller side holds less than this share of the "
                         "map's volume (default 0: off; needs --bsp)")
    ap.add_argument("--no-collapse", action="store_true",
                    help="list every cut separately instead of one row per chokepoint")
    ap.add_argument("--json", help="write the same data as JSON")
    ap.add_argument("--vmf-out", help="write the listed cuts as thin tool brushes in a VMF")
    args = ap.parse_args(argv)
    if args.selftest:
        return 1 if selftest() else 0
    if not args.prt:
        ap.error("the portal file is required (or --selftest)")
    try:
        run(args)
    except InputError as e:
        print(f"areaportal_candidates.py: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
