#!/usr/bin/env python3
"""
occluder_fixtures -- the small maps behind run_sightline_tests.py's "occluders" cases (issue #98).

    python occluder_fixtures.py <out dir>      # writes <name>.vmf for each fixture (to look at in Hammer)

vvis -occluders lets drawn opaque detail faces and displacements cut sight lines through a portal
chain.  Each fixture is built so that the answer is known by construction:

  hall_detail_wall    room A (x 0..512) and room B (x 1056..1568) joined by a hall (x 528..1040,
                      y 192..320, z 0..128).  A func_detail wall (x 776..792, opaque material)
                      closes the hall's middle and reaches 16 units into the hall's walls, floor and
                      ceiling.  No straight line from A to B misses it: the far pair is REMOVED.
  hall_detail_flush   the same wall cut exactly to the hall's cross-section (its edges lie on the
                      hall's walls).  Still closed: REMOVED.
  hall_detail_gap     the wall stops 32 units short of the hall's north wall (slot y 288..320, the
                      whole height of the hall).  A sees B through the slot: KEPT.  The slot is to
                      one side on purpose: the middle of every cross-section is then inside the
                      wall, so a test that only looked at one point of it would drop the pair.
  hall_detail_glass   the closed wall in occtest/glass ($translucent, from the map's pak: VBSP
                      cannot read it, so the texinfo has no translucent flag and only the VMT says
                      so): KEPT.
  hall_detail_glass_stock  the closed wall in GLASS/GLASSWINDOW007A ($translucent, which VBSP
                      reads and turns into the texinfo's translucent flag): KEPT.
  hall_detail_alphatest    the closed wall in occtest/fence ($alphatest, pak): KEPT.
  hall_detail_nodraw  the closed wall in occtest/nodraw (%compilenodraw, pak: VBSP draws it, the
                      VMT says nodraw): KEPT.
  hall_detail_water   the closed wall in occtest/water (Water shader, %compilewater, pak): KEPT.
  hall_detail_alpha   the closed wall in occtest/alpha_half ($alpha 0.5, pak): KEPT.  The key the
                      first build could not read (KeyValues::GetFloat(NULL, ...) picked the int
                      overload, so every VMT key read as its default).
  hall_detail_patch_glass  the closed wall in occtest/patch_glass, a patch whose include
                      ("occtest/patch_glass_base", spelled without materials/ and .vmt) carries
                      $translucent: KEPT.
  hall_detail_patch_opaque the closed wall in occtest/patch_opaque, a patch of an opaque material
                      whose include is spelled "occtest\\opaque_base.vmt": REMOVED, and the
                      soundness check must read the same include (it once read it as missing and
                      failed).
  hall_detail_alphafade    the closed wall in occtest/alphafade (Proxies { AlphaFade { resultVar
                      $alpha } }, pak): KEPT.
  hall_detail_proxy_name   the closed wall in occtest/proxy_name (Proxies { AlphaFade { resultVar
                      $color } }, pak): KEPT.  Only the block's name says alpha: the name half of the
                      proxy rule alone.
  hall_detail_proxy_value  the closed wall in occtest/proxy_value (Proxies { Sine { resultVar $alpha } },
                      pak): KEPT.  Only a value says alpha: the value half alone.
  hall_detail_depthblend   the closed wall in occtest/depthblend ($depthblend 1, pak): KEPT.
  hall_detail_softedges    the closed wall in occtest/softedges ($softedges 1, pak): KEPT.
  hall_card_oneside   the closed wall with only its side facing room A drawn (opaque); its other
                      sides are nodraw.  From room B the line meets the back of that face, which
                      the engine does not draw: B sees A, so the pair is KEPT.  A one-way test
                      would drop it.  It does not pin which way a face is drawn: a card is kept
                      whichever way it faces (a line is blocked only when blocked both ways).
  hall_card_pair      two such cards, one at x 776 drawn toward room A (normal -x, the odd plane
                      of its pair) and one at x 1000 drawn toward room B (normal +x, the even
                      plane): each room's lines meet a front, so the pair is REMOVED.  Turning
                      every face around leaves the verdict alone (blocked both ways is symmetric),
                      but turning only the faces on odd planes (the first build's dface.side bug)
                      makes both cards face B, and the pair is kept: that is what this pins.
  hall_card_nocull    the same card in occtest/nocull ($nocull, pak): drawn from both sides, so it
                      blocks from room B too: REMOVED.
  hall_detail_offplane the closed wall after the compile with one corner of its near face (the one
                      at x 776, y 320, z 128) moved 0.2 units off the face's plane, the way VBSP's
                      welding leaves faces up to 0.25 off: the face is a skew quad, and the test
                      runs over a slab of its real thickness.  REMOVED.
  hall_detail_reversed the closed wall after the compile with its near face (x 776, facing room A)
                      wound the other way (counter-clockwise seen from the front: its surfedges in
                      reverse order, signs flipped): which side the engine draws it on is not known,
                      so vvis and the checker both leave it out, and the far face alone cannot close
                      the hall (a line is blocked only when blocked both ways).  KEPT.
  hall_detail_alpha_text the closed wall in occtest/alpha_text ($alpha "1x": not a clean number, so
                      not trusted to mean opaque although atof reads it as 1, pak): KEPT.
  hall_slanted_far    the whole hall map moved to x, y 12288.. (float32 vertices there are rounded
                      to 1/1024), with the closed wall slanted (it runs 12 units further east at
                      its north end): its faces are off their planes by rounding, so the test runs
                      over a slab, not a plane.  REMOVED.
  valley_disp_hill    valley A (x 0..512) and valley B (x 1536..2048), floors at z 0, in one hall
                      1024 high.  Between them a trench (floor z -128) holds one power-4
                      displacement whose surface starts at z -64 under both valley floors (so no
                      line passes beneath it) and rises to a ridge at z 1112, inside the ceiling
                      slab (z 1024..1152), across the whole width.  Every line from A to B dips under
                      the ridge: REMOVED.
  valley_disp_low     the same with the ridge at z 128: lines pass over it: KEPT.
  valley_disp_glass   the high ridge in occtest/blend_glass (WorldVertexTransition, $translucent,
                      pak): KEPT.
  valley_disp_sheared the high ridge with every vertex pushed along a vector tilted 5 degrees from the
                      base normal, so the vertices move sideways (the crest 108 units east of where
                      it stands unsheared, the far slope compressed to a fifth of its width): a
                      sculpted terrain.  Its cells, projected along the base normal, are still
                      convex and all turn one way.  REMOVED.
  valley_disp_sewn    the high ridge built from two displacements side by side (split at y 256,
                      along the valleys), sewn edge to edge: every line from A to B passes over
                      the seam's line in projection, so only the two together close it: REMOVED.
  valley_disp_step    the same two halves with the north one 0.02 higher everywhere, so their
                      shared edge has a 0.02 step: a slit a line can pass through.  Displacements
                      are one surface only where the edge's vertices match exactly: KEPT (the
                      first build's 0.05 height tolerance sewed them and dropped the pair).

The displacement brush sits in the shell's floor slab, so the brush volume (which VBSP leaves
empty: a displacement brush is not solid) is inside solid and adds no pocket under the terrain.

Each fixture is a `Fixture`: "far" = a point in each of the two far areas (their clusters are the
pair the suite checks), "removed" = whether -occluders must drop that pair, "pak" = {path: text} of
files the suite adds to the compiled BSP's pakfile before vvis runs (materials VBSP never sees),
"material" and "why" = (patch_glass only) the reason vvis's -v line and the checker must give for the
wall's material, which shows its include was read, "full" = whether the -threads 1 and -nomergeflow
runs are made too, "visible" = whether a straight line connects a kept pair (the checker is then
told to find a clear segment: --kept).  Without -occluders the pair must be visible in every
fixture (the suite checks that too: it is what makes the fixture mean something).

RULE_VARIANTS (below the table) are not maps of their own: they reuse hall_detail_glass's compiled
map with another material in its pakfile, to pin the checker's own see-through rules one by one.
"""
from __future__ import annotations

import math
import struct
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

_THIS_DIR = Path(__file__).resolve().parent
sys.path[:0] = [str(_THIS_DIR.parent / "bspwalk")]           # vmfgen; it sets up scripts/lib itself
import vmfgen  # noqa: E402

MAT_OPAQUE = vmfgen.MAT_WALL                  # DEV/DEV_MEASUREGENERIC01: LightmappedGeneric, opaque
MAT_NODRAW = vmfgen.MAT_NODRAW
MAT_GLASS_STOCK = "GLASS/GLASSWINDOW007A"     # $translucent 1

_BASE = '"$basetexture" "dev/dev_measuregeneric01"'
PAK_VMTS = {
    "occtest/glass": f'"LightmappedGeneric"\n{{\n\t{_BASE}\n\t"$translucent" "1"\n}}\n',
    "occtest/fence": f'"LightmappedGeneric"\n{{\n\t{_BASE}\n\t"$alphatest" "1"\n}}\n',
    "occtest/nodraw": f'"LightmappedGeneric"\n{{\n\t{_BASE}\n\t"%compilenodraw" "1"\n}}\n',
    "occtest/water": '"Water"\n{\n\t"$normalmap" "dev/water_normal"\n\t"%compilewater" "1"\n}\n',
    "occtest/nocull": f'"LightmappedGeneric"\n{{\n\t{_BASE}\n\t"$nocull" "1"\n}}\n',
    "occtest/blend_glass": ('"WorldVertexTransition"\n{\n\t' + _BASE + '\n\t"$basetexture2" '
                            '"dev/dev_measuregeneric01"\n\t"$translucent" "1"\n}\n'),
    "occtest/alpha_half": f'"LightmappedGeneric"\n{{\n\t{_BASE}\n\t"$alpha" "0.5"\n}}\n',
    "occtest/patch_glass_base": f'"LightmappedGeneric"\n{{\n\t{_BASE}\n\t"$translucent" "1"\n}}\n',
    "occtest/patch_glass": ('"patch"\n{\n\t"include" "occtest/patch_glass_base"\n\t"insert"\n\t{\n\t\t'
                            + _BASE + '\n\t}\n}\n'),
    "occtest/opaque_base": f'"LightmappedGeneric"\n{{\n\t{_BASE}\n}}\n',
    "occtest/patch_opaque": ('"patch"\n{\n\t"include" "occtest\\opaque_base.vmt"\n\t"insert"\n\t{\n\t\t'
                             + _BASE + '\n\t}\n}\n'),
    "occtest/alphafade": ('"LightmappedGeneric"\n{\n\t' + _BASE + '\n\t"Proxies"\n\t{\n\t\t"AlphaFade"\n'
                          '\t\t{\n\t\t\t"resultVar" "$alpha"\n\t\t}\n\t}\n}\n'),
    # the two halves of the proxy rule alone: the block's NAME says alpha (its value is $color), and
    # a VALUE says alpha (no name does)
    "occtest/proxy_name": ('"LightmappedGeneric"\n{\n\t' + _BASE + '\n\t"Proxies"\n\t{\n\t\t"AlphaFade"\n'
                           '\t\t{\n\t\t\t"resultVar" "$color"\n\t\t}\n\t}\n}\n'),
    "occtest/proxy_value": ('"LightmappedGeneric"\n{\n\t' + _BASE + '\n\t"Proxies"\n\t{\n\t\t"Sine"\n'
                            '\t\t{\n\t\t\t"resultVar" "$alpha"\n\t\t}\n\t}\n}\n'),
    "occtest/alpha_text": f'"LightmappedGeneric"\n{{\n\t{_BASE}\n\t"$alpha" "1x"\n}}\n',
    "occtest/depthblend": f'"LightmappedGeneric"\n{{\n\t{_BASE}\n\t"$depthblend" "1"\n}}\n',
    "occtest/softedges": f'"LightmappedGeneric"\n{{\n\t{_BASE}\n\t"$softedges" "1"\n}}\n',
}


def _pak(*names):
    return {f"materials/{n}.vmt": PAK_VMTS[n] for n in names}


def _hall_map(name: str, wall: str, mat: str = MAT_OPAQUE, offset=(0, 0, 0)) -> vmfgen.Map:
    ox, oy, oz = offset

    def o(p):
        return (p[0] + ox, p[1] + oy, p[2] + oz)

    m = vmfgen.Map(name=name, description=f"vvis -occluders fixture: hall with a detail wall ({wall}, {mat})")
    m.room(o((0, 0, 0)), o((512, 512, 256)), openings=[("east", (192 + oy, 320 + oy, 0 + oz, 128 + oz))])
    m.room(o((528, 192, 0)), o((1040, 320, 128)), omit=["east", "west"])
    m.room(o((1056, 0, 0)), o((1568, 512, 256)), openings=[("west", (192 + oy, 320 + oy, 0 + oz, 128 + oz))])
    m.entity("info_player_start", origin=o((256, 256, 8)))
    m.marker(o((1312, 256, 8)))
    if wall == "closed":
        solids = [m.box(o((776, 176, -16)), o((792, 336, 144)), mat)]
    elif wall == "flush":
        solids = [m.box(o((776, 192, 0)), o((792, 320, 128)), mat)]
    elif wall == "gap":
        solids = [m.box(o((776, 176, -16)), o((792, 288, 144)), mat)]
    elif wall == "card":
        solids = [m.box(o((776, 176, -16)), o((792, 336, 144)), MAT_NODRAW, face_materials={"west": mat})]
    elif wall == "card_pair":
        solids = [m.box(o((776, 176, -16)), o((792, 336, 144)), MAT_NODRAW, face_materials={"west": mat}),
                  m.box(o((984, 176, -16)), o((1000, 336, 144)), MAT_NODRAW, face_materials={"east": mat})]
    elif wall == "slanted":
        corners = [(x, y, z) for (x, y) in ((770, 176), (786, 176), (798, 336), (782, 336)) for z in (-16, 144)]
        solids = [m.convex([o(c) for c in corners], mat)]
    else:
        raise ValueError(wall)
    m.brush_entity("func_detail", solids)
    return m


def _valley_map(name: str, ridge_z: float, mat: str = MAT_OPAQUE, sewn: bool = False,
                step: float = 0.0, shear: float = 0.0) -> vmfgen.Map:
    m = vmfgen.Map(name=name, description=f"vvis -occluders fixture: two valleys, displacement ridge at z {ridge_z:g}")
    m.room((0, 0, -128), (2048, 512, 1024), wall=128)
    m.box((0, 0, -128), (512, 512, 0))                      # valley A floor
    m.box((1536, 0, -128), (2048, 512, 0))                  # valley B floor
    # 17 columns along x (x = 448 + 72 j); columns 0, 1 and 15, 16 stay under the valley floors at
    # z -64; 7..9 (x 952..1096) are the ridge; the slopes between are linear.
    base_z, low_z = -128.0, -64.0
    ramp = [low_z, low_z] + [low_z + (ridge_z - low_z) * k / 6 for k in range(1, 6)] + [ridge_z] * 3
    ramp += list(reversed(ramp[:7]))
    assert len(ramp) == 17
    spans = [(-64, 256), (256, 576)] if sewn else [(-64, 576)]
    for i, (y0, y1) in enumerate(spans):
        hill = m.box((448, y0, -144), (1600, y1, -128))
        # heights depend on u (along x) only, so both halves agree along the shared edge y 256
        # (unless step lifts the second, north half)
        lift = step if i == 1 else 0.0
        # shear: the vertices move along a vector tilted `shear` degrees toward +x, by the distance that
        # keeps the height the same (height / cos), so they also move sideways by height * tan
        tilt = math.radians(shear)
        sd = m.displace(hill, "top", power=4, heights=lambda u, v, lift=lift: (ramp[round(u * 16)] - base_z + lift)
                        / math.cos(tilt), material=mat)
        if shear:
            vec = " ".join(f"{c:.6f}" for c in (math.sin(tilt), 0.0, math.cos(tilt)))
            sd.disp["normals"] = [" ".join([vec] * 17) for _ in range(17)]
    m.entity("info_player_start", origin=(256, 256, 8))
    m.marker((1792, 256, 8))
    return m


# Room A's far point is in its upper back corner: VBSP puts the slab of room A in front of the
# doorway (y 192..320, z 0..128) and the hall up to x 1024 in ONE leaf, so that cluster holds the
# wall itself and its east part sees room B whatever the wall is.  The corner's cluster reaches B
# only through the hall.
HALL_FAR = [(256, 448, 192), (1312, 256, 64)]
# a whole number of VBSP blocks (1024), so the block grid cuts this copy where it cuts the first one:
# a grid line along the hall would split the wall's leaf with a portal across the wall's plane, and
# the test (rightly) does not block across a portal that straddles the occluder
FAR_OFFSET = (12288, 12288, 0)
HALL_FAR_OFFSET = [tuple(p[k] + FAR_OFFSET[k] for k in range(3)) for p in HALL_FAR]
VALLEY_FAR = [(256, 256, 64), (1792, 256, 64)]

def reverse_wall_face(bsp: Path) -> None:
    """Winds the near face of the closed wall (the world face on the plane x = 776 facing -x) the
    other way round, in the BSP file's surfedge lump: the same vertices, first vertex kept, in
    reverse order (each surfedge is the reverse of the one it replaces)."""
    data = bytearray(bsp.read_bytes())
    p_ofs, _ = _lump(data, 1)
    f_ofs, _ = _lump(data, 7)
    se_ofs, _ = _lump(data, 13)
    m_ofs, _ = _lump(data, 14)
    first, count = struct.unpack_from("<2i", data, m_ofs + 40)
    done = 0
    for fi in range(first, first + count):
        planenum, = struct.unpack_from("<H", data, f_ofs + 56 * fi)
        nx, ny, nz, dist = struct.unpack_from("<4f", data, p_ofs + 20 * planenum)
        if (nx, ny, nz) != (-1.0, 0.0, 0.0) or abs(dist + 776.0) > 1e-3:
            continue
        firstedge, numedges = struct.unpack_from("<ih", data, f_ofs + 56 * fi + 4)
        old = [struct.unpack_from("<i", data, se_ofs + 4 * (firstedge + k))[0] for k in range(numedges)]
        for k in range(numedges):
            struct.pack_into("<i", data, se_ofs + 4 * (firstedge + k), -old[(-k - 1) % numedges])
        done += 1
    if not done:
        raise RuntimeError("no world face on the plane x = 776 facing -x: the fixture is broken")
    bsp.write_bytes(bytes(data))


def _lump(data: bytes, index: int):
    ofs, length = struct.unpack_from("<ii", data, 8 + 16 * index)
    return ofs, length


def nudge_wall_corner(bsp: Path, dx: float = 0.2) -> None:
    """Moves the vertex at the north-top corner (largest y, then z) of the near face of the closed
    wall (the world face on the plane x = 776 facing -x) by dx along +x, in the BSP file's vertex
    lump.  The vertex lies on the hall's north wall and ceiling too, but moving it along x keeps it on
    both planes, so only the wall's face goes off its plane (the corner is 0.2 off, three corners on
    it)."""
    data = bytearray(bsp.read_bytes())
    p_ofs, _ = _lump(data, 1)
    v_ofs, _ = _lump(data, 3)
    f_ofs, _ = _lump(data, 7)
    e_ofs, _ = _lump(data, 12)
    se_ofs, _ = _lump(data, 13)
    m_ofs, _ = _lump(data, 14)
    first, count = struct.unpack_from("<2i", data, m_ofs + 40)
    corner = None
    for fi in range(first, first + count):
        planenum, = struct.unpack_from("<H", data, f_ofs + 56 * fi)
        nx, ny, nz, dist = struct.unpack_from("<4f", data, p_ofs + 20 * planenum)
        if (nx, ny, nz) != (-1.0, 0.0, 0.0) or abs(dist + 776.0) > 1e-3:
            continue
        firstedge, numedges = struct.unpack_from("<ih", data, f_ofs + 56 * fi + 4)
        verts = []
        for k in range(numedges):
            se, = struct.unpack_from("<i", data, se_ofs + 4 * (firstedge + k))
            v0, v1 = struct.unpack_from("<2H", data, e_ofs + 4 * abs(se))
            vi = v0 if se >= 0 else v1
            verts.append((struct.unpack_from("<3f", data, v_ofs + 12 * vi), vi))
        best = max(verts, key=lambda t: (t[0][1], t[0][2]))
        if corner is None or (best[0][1], best[0][2]) > (corner[0][1], corner[0][2]):
            corner = best
    if corner is None:
        raise RuntimeError("no world face on the plane x = 776 facing -x: the fixture is broken")
    (x, y, z), vi = corner
    struct.pack_into("<3f", data, v_ofs + 12 * vi, x + dx, y, z)
    bsp.write_bytes(bytes(data))


@dataclass
class Fixture:
    name: str
    build: Callable[[], vmfgen.Map]
    far: list                       # a point in each of the two far areas
    removed: bool                   # -occluders must drop the pair (else keep it)
    pak: dict = field(default_factory=dict)   # files added to the compiled BSP's pakfile
    # the reason the wall's material must be called see-through for, by vvis (its -v line "occluder
    # material NAME: no (REASON)") and by the checker; only for hall_detail_patch_glass, whose pair
    # a patch whose include did not resolve would keep too (a material that cannot be read is not an
    # occluder), so the kept verdict alone does not show the include was read
    material: str = ""
    why: str = ""
    full: bool = True               # False: no -threads 1 and -nomergeflow runs (a material rule does not
                                    # touch the flow hooks; those two runs cost the most)
    visible: bool = True            # a kept pair a straight line connects, which the checker must find
                                    # (--kept); False where the pair is kept only because a slit is too
                                    # thin to prove (valley_disp_step)
    post: "Callable[[Path], None] | None" = None   # edits the compiled BSP before anything else uses it


# name, wall builder, far points, removed by -occluders, pak files, ...
FIXTURES = [
    Fixture("hall_detail_wall", lambda: _hall_map("hall_detail_wall", "closed"), HALL_FAR, True),
    Fixture("hall_detail_flush", lambda: _hall_map("hall_detail_flush", "flush"), HALL_FAR, True),
    Fixture("hall_detail_gap", lambda: _hall_map("hall_detail_gap", "gap"), HALL_FAR, False),
    Fixture("hall_detail_glass", lambda: _hall_map("hall_detail_glass", "closed", "OCCTEST/GLASS"), HALL_FAR, False,
            _pak("occtest/glass")),
    Fixture("hall_detail_glass_stock", lambda: _hall_map("hall_detail_glass_stock", "closed", MAT_GLASS_STOCK),
            HALL_FAR, False),
    Fixture("hall_detail_alphatest", lambda: _hall_map("hall_detail_alphatest", "closed", "OCCTEST/FENCE"), HALL_FAR,
            False, _pak("occtest/fence")),
    Fixture("hall_detail_nodraw", lambda: _hall_map("hall_detail_nodraw", "closed", "OCCTEST/NODRAW"), HALL_FAR,
            False, _pak("occtest/nodraw")),
    Fixture("hall_detail_water", lambda: _hall_map("hall_detail_water", "closed", "OCCTEST/WATER"), HALL_FAR, False,
            _pak("occtest/water")),
    Fixture("hall_detail_alpha", lambda: _hall_map("hall_detail_alpha", "closed", "OCCTEST/ALPHA_HALF"), HALL_FAR,
            False, _pak("occtest/alpha_half")),
    Fixture("hall_detail_patch_glass", lambda: _hall_map("hall_detail_patch_glass", "closed", "OCCTEST/PATCH_GLASS"),
            HALL_FAR, False, _pak("occtest/patch_glass", "occtest/patch_glass_base"), "OCCTEST/PATCH_GLASS",
            "$translucent"),
    Fixture("hall_detail_patch_opaque", lambda: _hall_map("hall_detail_patch_opaque", "closed", "OCCTEST/PATCH_OPAQUE"),
            HALL_FAR, True, _pak("occtest/patch_opaque", "occtest/opaque_base")),
    Fixture("hall_detail_alphafade", lambda: _hall_map("hall_detail_alphafade", "closed", "OCCTEST/ALPHAFADE"),
            HALL_FAR, False, _pak("occtest/alphafade")),
    Fixture("hall_detail_proxy_name", lambda: _hall_map("hall_detail_proxy_name", "closed", "OCCTEST/PROXY_NAME"),
            HALL_FAR, False, _pak("occtest/proxy_name"), full=False),
    Fixture("hall_detail_proxy_value", lambda: _hall_map("hall_detail_proxy_value", "closed", "OCCTEST/PROXY_VALUE"),
            HALL_FAR, False, _pak("occtest/proxy_value"), full=False),
    Fixture("hall_detail_depthblend", lambda: _hall_map("hall_detail_depthblend", "closed", "OCCTEST/DEPTHBLEND"),
            HALL_FAR, False, _pak("occtest/depthblend")),
    Fixture("hall_detail_softedges", lambda: _hall_map("hall_detail_softedges", "closed", "OCCTEST/SOFTEDGES"),
            HALL_FAR, False, _pak("occtest/softedges")),
    Fixture("hall_card_oneside", lambda: _hall_map("hall_card_oneside", "card"), HALL_FAR, False),
    Fixture("hall_card_pair", lambda: _hall_map("hall_card_pair", "card_pair"), HALL_FAR, True),
    Fixture("hall_card_nocull", lambda: _hall_map("hall_card_nocull", "card", "OCCTEST/NOCULL"), HALL_FAR, True,
            _pak("occtest/nocull")),
    Fixture("hall_detail_reversed", lambda: _hall_map("hall_detail_reversed", "closed"), HALL_FAR, False,
            post=reverse_wall_face),
    Fixture("hall_detail_alpha_text", lambda: _hall_map("hall_detail_alpha_text", "closed", "OCCTEST/ALPHA_TEXT"),
            HALL_FAR, False, _pak("occtest/alpha_text"), full=False),
    Fixture("hall_detail_offplane", lambda: _hall_map("hall_detail_offplane", "closed"), HALL_FAR, True,
            post=nudge_wall_corner),
    Fixture("hall_slanted_far", lambda: _hall_map("hall_slanted_far", "slanted", offset=FAR_OFFSET),
            HALL_FAR_OFFSET, True),
    Fixture("valley_disp_hill", lambda: _valley_map("valley_disp_hill", 1112), VALLEY_FAR, True),
    Fixture("valley_disp_low", lambda: _valley_map("valley_disp_low", 128), VALLEY_FAR, False),
    Fixture("valley_disp_glass", lambda: _valley_map("valley_disp_glass", 1112, "OCCTEST/BLEND_GLASS"), VALLEY_FAR,
            False, _pak("occtest/blend_glass")),
    Fixture("valley_disp_sheared", lambda: _valley_map("valley_disp_sheared", 1112, shear=5.0), VALLEY_FAR, True),
    Fixture("valley_disp_sewn", lambda: _valley_map("valley_disp_sewn", 1112, sewn=True), VALLEY_FAR, True),
    Fixture("valley_disp_step", lambda: _valley_map("valley_disp_step", 1112, sewn=True, step=0.02), VALLEY_FAR,
            False, visible=False),
]


# ---------------------------------------------------------------------------
# The checker's see-through rules, one fixture each (issue #192).
#
# vvis_occluder_check.py decides which faces are opaque with its own rules.  A removed pair checks
# them one way (an opaque face vvis did not use blocks, so a rule too strict never shows); a KEPT pair
# checks the other: the pair is visible, so a clear sampled segment must exist, and a rule missing
# from the checker leaves a see-through wall opaque, which stops every segment.  The variants below
# put one wall material after another into ONE compiled map, the hall_detail_glass fixture's: only
# its pakfile (the VMT) and, for the texinfo rules, the texinfo flags of the wall's faces change.
# Each variant is run as the checker's own check (--kept: a clear segment must exist), and once more
# per rule set in `pins` with those rules switched off (--disable-rule): that run must FAIL.  The
# pins cover every name of the checker's --list-rules (checked by hand when a rule is added).
#
# "missing" (a material that cannot be read is see-through) is pinned only together with "shader":
# an unread material has no shader, so the shader rule calls it see-through as well and either one
# alone is enough.

RULE_TEMPLATE = "hall_detail_glass"          # the compiled fixture the variants reuse
RULE_MATERIAL = "OCCTEST/GLASS"              # its wall's material ...
RULE_VMT = "materials/occtest/glass.vmt"     # ... and the file that says what it is


@dataclass
class RuleVariant:
    name: str
    vmt: "str | None"               # the text of RULE_VMT (None: the file is not in the pakfile)
    extra: dict = field(default_factory=dict)  # more pakfile files {path: text}
    texflags: int = 0               # texinfo flags set on the wall's faces after the compile
    why: str = ""                   # what the checker must call the wall's material (a reason, or "opaque")
    pins: tuple = ()                # rule sets: switched off together, each must make the kept check fail
    pins_expect: tuple = ()         # rule sets the kept check cannot see (an unread material is see-through
                                    # anyway): switched off, the material's reason must no longer match
    control: bool = False           # an opaque wall: the kept check must FAIL (no clear segment)


def _vmt(*items: str, shader: str = "LightmappedGeneric") -> str:
    return f'"{shader}"\n{{\n\t{_BASE}\n' + "".join(f"\t{i}\n" for i in items) + "}\n"


_OPAQUE_BASE = {"materials/occtest/opaque_base.vmt": _vmt()}
VMT_KEYS = ["$translucent", "$alphatest", "$additive", "$vertexalpha", "$distancealpha", "$decal", "$depthblend",
            "$softedges", "$no_draw", "%compilenodraw", "%compilewater", "%compileslime", "%compilefog",
            "%compilesky", "%compile2dsky", "%compiletrigger", "%compileclip", "%compileplayerclip",
            "%compilenpcclip", "%compilehint", "%compileskip", "%compileinvisible", "%compileorigin",
            "%compileareaportal", "%compileoccluder", "%compileblocklight"]
TEXINFO_FLAGS = [(0x2, "sky2d"), (0x4, "sky"), (0x8, "warp"), (0x10, "trans"), (0x40, "trigger"),
                 (0x80, "nodraw"), (0x100, "hint"), (0x200, "skip")]


def _proxy(name: str, var: str, value: str) -> str:
    return _vmt('"Proxies"\n\t{\n\t\t"' + name + '"\n\t\t{\n\t\t\t"' + var + '" "' + value + '"\n\t\t}\n\t}')


RULE_VARIANTS = (
    [RuleVariant("opaque control", _vmt(), control=True)]
    + [RuleVariant(f"vmt {k}", _vmt(f'"{k}" "1"'), pins=((k,),)) for k in VMT_KEYS]
    + [RuleVariant("vmt $alpha 0.5", _vmt('"$alpha" "0.5"'), pins=(("$alpha",),)),
       RuleVariant("vmt $alpha 1x", _vmt('"$alpha" "1x"'), pins=(("$alpha",),)),
       RuleVariant("vmt $translucent yes", _vmt('"$translucent" "yes"'), pins=(("$translucent",),)),
       RuleVariant("proxy name", _proxy("AlphaFade", "resultVar", "$color"), pins=(("proxy-key",),)),
       RuleVariant("proxy value alpha", _proxy("Sine", "resultVar", "$alpha"), pins=(("proxy-value:alpha",),)),
       RuleVariant("proxy value translucent", _proxy("Equals", "srcVar1", "$translucent"), pins=(("proxy-value:$translucent",),)),
       RuleVariant("conditional block", _vmt('">=dx90"\n\t{\n\t\t"$translucent" "1"\n\t}'), pins=(("nested-blocks",),)),
       RuleVariant("patch insert block",
                   '"patch"\n{\n\t"include" "occtest/opaque_base"\n\t"insert"\n\t{\n\t\t"$translucent" "1"\n\t}\n}\n',
                   extra=_OPAQUE_BASE, pins=(("nested-blocks",),)),
       RuleVariant("patch include", PAK_VMTS["occtest/patch_glass"],
                   extra={"materials/occtest/patch_glass_base.vmt": PAK_VMTS["occtest/patch_glass_base"]},
                   why="$translucent", pins=(("include-keys",),), pins_expect=(("patch-include",),)),
       RuleVariant("other shader", _vmt(shader="UnlitTwoTexture"), pins=(("shader",),)),
       RuleVariant("no material file", None, pins=(("missing", "shader"),))]
    + [RuleVariant(f"texinfo {n}", _vmt(), texflags=b, pins=((f"texinfo:{n}",),))
       for b, n in TEXINFO_FLAGS]
)


def write_all(out_dir: Path, only=None):
    """Writes every fixture's VMF into out_dir (only those named in `only`, when given); returns
    [(Fixture, vmf path)]."""
    out_dir.mkdir(parents=True, exist_ok=True)
    out = []
    for fx in FIXTURES:
        if only is not None and fx.name not in only:
            continue
        vmf = out_dir / f"{fx.name}.vmf"
        # not Map.write: its validate() wants bspwalk expectations, which these maps do not have
        vmfgen.VMFWriter().write_file(fx.build().to_kv(), str(vmf))
        out.append((fx, vmf))
    return out


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__.strip().splitlines()[2], file=sys.stderr)
        sys.exit(2)
    for _fx, vmf in write_all(Path(sys.argv[1])):
        print(vmf)
