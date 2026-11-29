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
  valley_disp_sewn    the high ridge built from two displacements side by side (split at y 256,
                      along the valleys), sewn edge to edge: every line from A to B passes over
                      the seam's line in projection, so only the two together close it: REMOVED.
  valley_disp_step    the same two halves with the north one 0.02 higher everywhere, so their
                      shared edge has a 0.02 step: a slit a line can pass through.  Displacements
                      are one surface only where the edge's vertices match exactly: KEPT (the
                      first build's 0.05 height tolerance sewed them and dropped the pair).

The displacement brush sits in the shell's floor slab, so the brush volume (which VBSP leaves
empty: a displacement brush is not solid) is inside solid and adds no pocket under the terrain.

Each fixture's spec: "far" = a point in each of the two far areas (their clusters are the pair the
suite checks), "removed" = whether -occluders must drop that pair, "pak" = {path: text} of files
the suite adds to the compiled BSP's pakfile before vvis runs (materials VBSP never sees).  Without
-occluders the pair must be visible in every fixture (the suite checks that too: it is what makes
the fixture mean something).
"""
from __future__ import annotations

import sys
from pathlib import Path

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
                step: float = 0.0) -> vmfgen.Map:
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
        m.displace(hill, "top", power=4, heights=lambda u, v, lift=lift: ramp[round(u * 16)] - base_z + lift,
                   material=mat)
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

# (name, builder, far points, removed by -occluders, pak files)
FIXTURES = [
    ("hall_detail_wall", lambda: _hall_map("hall_detail_wall", "closed"), HALL_FAR, True, {}),
    ("hall_detail_flush", lambda: _hall_map("hall_detail_flush", "flush"), HALL_FAR, True, {}),
    ("hall_detail_gap", lambda: _hall_map("hall_detail_gap", "gap"), HALL_FAR, False, {}),
    ("hall_detail_glass", lambda: _hall_map("hall_detail_glass", "closed", "OCCTEST/GLASS"), HALL_FAR, False,
     _pak("occtest/glass")),
    ("hall_detail_glass_stock", lambda: _hall_map("hall_detail_glass_stock", "closed", MAT_GLASS_STOCK), HALL_FAR,
     False, {}),
    ("hall_detail_alphatest", lambda: _hall_map("hall_detail_alphatest", "closed", "OCCTEST/FENCE"), HALL_FAR,
     False, _pak("occtest/fence")),
    ("hall_detail_nodraw", lambda: _hall_map("hall_detail_nodraw", "closed", "OCCTEST/NODRAW"), HALL_FAR, False,
     _pak("occtest/nodraw")),
    ("hall_detail_water", lambda: _hall_map("hall_detail_water", "closed", "OCCTEST/WATER"), HALL_FAR, False,
     _pak("occtest/water")),
    ("hall_detail_alpha", lambda: _hall_map("hall_detail_alpha", "closed", "OCCTEST/ALPHA_HALF"), HALL_FAR, False,
     _pak("occtest/alpha_half")),
    ("hall_detail_patch_glass", lambda: _hall_map("hall_detail_patch_glass", "closed", "OCCTEST/PATCH_GLASS"),
     HALL_FAR, False, _pak("occtest/patch_glass", "occtest/patch_glass_base")),
    ("hall_detail_patch_opaque", lambda: _hall_map("hall_detail_patch_opaque", "closed", "OCCTEST/PATCH_OPAQUE"),
     HALL_FAR, True, _pak("occtest/patch_opaque", "occtest/opaque_base")),
    ("hall_detail_alphafade", lambda: _hall_map("hall_detail_alphafade", "closed", "OCCTEST/ALPHAFADE"), HALL_FAR,
     False, _pak("occtest/alphafade")),
    ("hall_detail_depthblend", lambda: _hall_map("hall_detail_depthblend", "closed", "OCCTEST/DEPTHBLEND"),
     HALL_FAR, False, _pak("occtest/depthblend")),
    ("hall_detail_softedges", lambda: _hall_map("hall_detail_softedges", "closed", "OCCTEST/SOFTEDGES"),
     HALL_FAR, False, _pak("occtest/softedges")),
    ("hall_card_oneside", lambda: _hall_map("hall_card_oneside", "card"), HALL_FAR, False, {}),
    ("hall_card_pair", lambda: _hall_map("hall_card_pair", "card_pair"), HALL_FAR, True, {}),
    ("hall_card_nocull", lambda: _hall_map("hall_card_nocull", "card", "OCCTEST/NOCULL"), HALL_FAR, True,
     _pak("occtest/nocull")),
    ("hall_slanted_far", lambda: _hall_map("hall_slanted_far", "slanted", offset=FAR_OFFSET), HALL_FAR_OFFSET, True,
     {}),
    ("valley_disp_hill", lambda: _valley_map("valley_disp_hill", 1112), VALLEY_FAR, True, {}),
    ("valley_disp_low", lambda: _valley_map("valley_disp_low", 128), VALLEY_FAR, False, {}),
    ("valley_disp_glass", lambda: _valley_map("valley_disp_glass", 1112, "OCCTEST/BLEND_GLASS"), VALLEY_FAR, False,
     _pak("occtest/blend_glass")),
    ("valley_disp_sewn", lambda: _valley_map("valley_disp_sewn", 1112, sewn=True), VALLEY_FAR, True, {}),
    ("valley_disp_step", lambda: _valley_map("valley_disp_step", 1112, sewn=True, step=0.02), VALLEY_FAR, False,
     {}),
]


def write_all(out_dir: Path):
    """Writes every fixture's VMF into out_dir; returns [(name, vmf path, far points, removed, pak)]."""
    out_dir.mkdir(parents=True, exist_ok=True)
    out = []
    for name, build, far, removed, pak in FIXTURES:
        vmf = out_dir / f"{name}.vmf"
        # not Map.write: its validate() wants bspwalk expectations, which these maps do not have
        vmfgen.VMFWriter().write_file(build().to_kv(), str(vmf))
        out.append((name, vmf, far, removed, pak))
    return out


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__.strip().splitlines()[2], file=sys.stderr)
        sys.exit(2)
    for name, vmf, _, _, _ in write_all(Path(sys.argv[1])):
        print(vmf)
