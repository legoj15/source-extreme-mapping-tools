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
  hall_detail_glass   the closed wall in a $translucent material (glass): KEPT.
  valley_disp_hill    valley A (x 0..512) and valley B (x 1536..2048), floors at z 0, in one hall
                      1024 high.  Between them a trench (floor z -128) holds one power-4
                      displacement whose surface starts at z -64 under both valley floors (so no
                      line passes beneath it) and rises to a ridge at z 1112, inside the ceiling
                      slab (z 1024..1152), across the whole width.  Every line from A to B dips under
                      the ridge: REMOVED.
  valley_disp_low     the same with the ridge at z 128: lines pass over it: KEPT.

The displacement brush sits in the shell's floor slab, so the brush volume (which VBSP leaves
empty: a displacement brush is not solid) is inside solid and adds no pocket under the terrain.

Each fixture's spec: "far" = a point in each of the two far areas (their clusters are the pair the
suite checks), "removed" = whether -occluders must drop that pair.  Without -occluders the pair
must be visible in every fixture (the suite checks that too: it is what makes the fixture mean
something).
"""
from __future__ import annotations

import sys
from pathlib import Path

_THIS_DIR = Path(__file__).resolve().parent
sys.path[:0] = [str(_THIS_DIR.parent / "bspwalk")]           # vmfgen; it sets up scripts/lib itself
import vmfgen  # noqa: E402

MAT_OPAQUE = vmfgen.MAT_WALL                  # DEV/DEV_MEASUREGENERIC01: LightmappedGeneric, opaque
MAT_GLASS = "GLASS/GLASSWINDOW007A"           # $translucent 1


def _hall_map(name: str, wall: str) -> vmfgen.Map:
    m = vmfgen.Map(name=name, description=f"vvis -occluders fixture: hall with a detail wall ({wall})")
    m.room((0, 0, 0), (512, 512, 256), openings=[("east", (192, 320, 0, 128))])
    m.room((528, 192, 0), (1040, 320, 128), omit=["east", "west"])
    m.room((1056, 0, 0), (1568, 512, 256), openings=[("west", (192, 320, 0, 128))])
    m.entity("info_player_start", origin=(256, 256, 8))
    m.marker((1312, 256, 8))
    if wall == "closed":
        boxes, mat = [((776, 176, -16), (792, 336, 144))], MAT_OPAQUE
    elif wall == "flush":
        boxes, mat = [((776, 192, 0), (792, 320, 128))], MAT_OPAQUE
    elif wall == "gap":
        boxes, mat = [((776, 176, -16), (792, 288, 144))], MAT_OPAQUE
    elif wall == "glass":
        boxes, mat = [((776, 176, -16), (792, 336, 144))], MAT_GLASS
    else:
        raise ValueError(wall)
    m.brush_entity("func_detail", [m.box(lo, hi, mat) for lo, hi in boxes])
    return m


def _valley_map(name: str, ridge_z: float) -> vmfgen.Map:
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
    hill = m.box((448, -64, -144), (1600, 576, -128))
    m.displace(hill, "top", power=4, heights=lambda u, v: ramp[round(u * 16)] - base_z, material=MAT_OPAQUE)
    m.entity("info_player_start", origin=(256, 256, 8))
    m.marker((1792, 256, 8))
    return m


# Room A's far point is in its upper back corner: VBSP puts the slab of room A in front of the
# doorway (y 192..320, z 0..128) and the hall up to x 1024 in ONE leaf, so that cluster holds the
# wall itself and its east part sees room B whatever the wall is.  The corner's cluster reaches B
# only through the hall.
HALL_FAR = [(256, 448, 192), (1312, 256, 64)]

# (name, builder, far points, removed by -occluders)
FIXTURES = [
    ("hall_detail_wall", lambda: _hall_map("hall_detail_wall", "closed"), HALL_FAR, True),
    ("hall_detail_flush", lambda: _hall_map("hall_detail_flush", "flush"), HALL_FAR, True),
    ("hall_detail_gap", lambda: _hall_map("hall_detail_gap", "gap"), HALL_FAR, False),
    ("hall_detail_glass", lambda: _hall_map("hall_detail_glass", "glass"), HALL_FAR, False),
    ("valley_disp_hill", lambda: _valley_map("valley_disp_hill", 1112), [(256, 256, 64), (1792, 256, 64)], True),
    ("valley_disp_low", lambda: _valley_map("valley_disp_low", 128), [(256, 256, 64), (1792, 256, 64)], False),
]


def write_all(out_dir: Path):
    """Writes every fixture's VMF into out_dir; returns [(name, vmf path, far points, removed)]."""
    out_dir.mkdir(parents=True, exist_ok=True)
    out = []
    for name, build, far, removed in FIXTURES:
        vmf = out_dir / f"{name}.vmf"
        # not Map.write: its validate() wants bspwalk expectations, which these maps do not have
        vmfgen.VMFWriter().write_file(build().to_kv(), str(vmf))
        out.append((name, vmf, far, removed))
    return out


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__.strip().splitlines()[2], file=sys.stderr)
        sys.exit(2)
    for name, vmf, _, _ in write_all(Path(sys.argv[1])):
        print(vmf)
