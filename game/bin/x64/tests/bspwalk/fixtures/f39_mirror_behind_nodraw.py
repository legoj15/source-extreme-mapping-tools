"""
f39 -- a face seen only in a water reflection, past a structural nodraw wall (#140).

VVIS takes a structural nodraw brush for solid; the engine draws nothing for it, so a view passes
through.  The engine draws a water reflection with the player's own PVS (viewrender.cpp: the
reflection view sets no visibility of its own).  So a face the water's clusters do not hold in
their PVS can still show in the water, when the PVS of an eye that sees the water holds it.  A
walker that skips a (face, mirror) pair on the water's PVS alone hides it: that is what this
fixture is for.  f17 is the other half (a face only the water's PVS holds).

Geometry (x east, y north, z up; interior bounds z 0..256, 16u walls):
    P  player room   x 0..512     y -144..256   info_player_start (128,160,1); playerclip x 300..316
    W  water arm     x 512..700   y 0..256      pool z -64..-4 (DEV/DEV_WATER3_EXP), open to P
    C  corridor      x 512..716   y -144..-16   open to P and to R
    R  far room      x 716..1024  y -144..256
    wall W|C         x 512..716   y -16..0      opaque
    N                x 700..716   y 0..256      structural, every side nodraw: between W and R
    D                x 690..700   y 0..256 z 24..256   func_detail, opaque: hangs in front of N
    B                x 1008..1024 y 128..240 z 64..128 func_detail, against R's east wall

B's west side (x 1008, faces -x) is the face.
PVS: P sees R down C, so P's clusters hold R's.  W reaches R only through N, or back west through P
and east again down C, which no straight line does, so W's clusters do not hold R's.
No direct eye: eyes have x <= 284 and z >= 14 (a dead player).  Down C a line leaves y -144..-16 at
x 716 with slope at most 128/432, so it is at y <= 71 at x 1008.  Over W it passes D under z 24 at
x 690, so from z 14 at x 284 it is at z <= 32 at x 1008.  B has y >= 128 and z >= 64.
In the water: E = (250,160,64) mirrored about z -4 is (250,160,-72).  The line to P = (1008,160,z)
of slope 0.2 meets the water at x 590, clears the pool's west rim (x 512, z 0) by 11u, passes under
D at x 700 at z 18 and through N, and is at z 79.6 at x 1008, on B.
"""
import vmfgen

NAME = "f39_mirror_behind_nodraw"
DESCRIPTION = ("A block seen only in a water reflection through a structural nodraw wall: the water's PVS does not "
               "hold it, the player's does, and the engine draws the reflection with the player's.")

WATER_MAT = "DEV/DEV_WATER3_EXP"
CLIP_MAT = "TOOLS/TOOLSPLAYERCLIP"
WATER_Z = -4.0


def build(m: vmfgen.Map) -> None:
    # the reflection line of the docstring
    E, slope = (250.0, 160.0, 64.0), 0.2
    h = E[2] - WATER_Z
    xq = E[0] + h / slope
    assert 512 < xq < 690 and WATER_Z + slope * (xq - 512) > 8
    assert WATER_Z + slope * (700 - xq) < 24 - 4
    assert 64 + 8 < WATER_Z + slope * (1008 - xq) < 128 - 8
    # no direct line: under D from the lowest eye, and down the corridor
    assert 14 + (24 - 14) * (1008 - 284) / (690 - 284) < 64 - 16
    assert -16 + 128.0 / (716 - 284) * (1008 - 716) < 128 - 16

    shell = m.room((0, -144, 0), (1024, 256, 256), floor=False)
    m.entity("info_player_start", origin=(128, 160, 1), angles="0 0 0")
    # floor, with the pool's hole (x 512..700, y 0..256)
    m.box((-16, -160, -80), (512, 272, 0))
    m.box((700, -160, -80), (1040, 272, 0))
    m.box((512, -160, -80), (700, 0, 0))
    m.box((512, 256, -80), (700, 272, 0))
    m.box((512, 0, -80), (700, 256, -64))
    water = m.box((512, 0, -64), (700, 256, WATER_Z), material=WATER_MAT, tag="water")
    m.box((300, -144, 0), (316, 256, 256), material=CLIP_MAT, tag="playerclip")
    m.box((512, -16, 0), (716, 0, 256))
    nodraw = m.box((700, 0, 0), (716, 256, 256), material=vmfgen.MAT_NODRAW, tag="nodraw wall")
    drape = m.box((690, 0, 24), (700, 256, 256))
    block = m.box((1008, 128, 64), (1024, 240, 128))
    m.brush_entity("func_detail", [drape])
    m.brush_entity("func_detail", [block])

    m.expect_visible(block.side("west"), "second camera: the mirrored eye (250,160,-72) sees it off the water at "
                                         "x 590, under the drape and through the nodraw wall")
    m.expect_visible(water.side("top"), "control: the water surface, seen from the player room")
    m.expect_visible(drape.side("west"), "control: the drape, seen from the player room")
    m.expect_hidden(block.side("top"), "block top z 128 (+z): every eye that could see over it is below it")

    m.expect_reach((128, 160, 0), "player room floor")
    m.expect_no_reach((900, 160, 0), "far room: the playerclip closes the player room")

    # verify_expectations.py (#19)
    m.verify_floor(0, -144, 300, 256, 0, "player room floor, up to the playerclip")
    m.verify_skip_solid(nodraw)     # every side nodraw: it draws nothing
    m.verify_mirror(WATER_Z, 512, 0, 700, 256, "expensive water")
    m.note(f"Reflection E={E} -> Q=({xq:g},160,{WATER_Z:g}) -> B at z {WATER_Z + slope * (1008 - xq):g}.")
