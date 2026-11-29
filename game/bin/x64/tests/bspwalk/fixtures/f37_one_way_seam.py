"""
f37 -- two stacked one-way brushes hide what is behind them, sight lines down their seam included (#77).

On d1_trainstation_02 a storefront is two world brushes stacked on one plane, both with a
nodraw side facing the store behind them (one-way occluders) and the same drawn street side.
The lower brush's top is nodraw, and the upper brush covers it.  A sight line from the street
that crossed the street side exactly on the seam line between the two entered the lower brush
on an edge where its drawn street side and its nodraw top tie, and bspwalk read a tied nodraw
side as an open entry: it saw through the brush into the store, onto a door panel no player
sees.  In the engine that line meets the drawn street faces of both brushes.  A nodraw side
is an open entry only where open space lies beyond it at the entry point; here the upper brush
covers it.

W is func_detail, so VVIS sees through it and the store is in the spawn room's PVS: tier A
cannot hide it and the face pass decides.  An outer shell seals the map, since detail does not.

Geometry (x east, y north, z up; interior bounds, 16u walls):
    S  spawn room   x 0..512    y 0..512   z 0..192   east wall omitted (W closes it)
    W  wall         x 512..528  y -16..528, func_detail:
         L  lower   z -16..61     east side and top nodraw (the top is under U)
         U  upper   z 61..208     east side and bottom nodraw (the bottom is on L); the seam plane z = 61
    T  store        x 528..784  y 0..512   z 0..192   west wall omitted (W)
    B  block in T   x 736..752  y 240..272 z 0..80    its west side faces W
    C  block in T   x 736..752  y 112..144 z 80..112  its west side faces W
    O  outer shell, interior x -64..848  y -64..592  z -64..272, around everything.
    info_player_start at (128, 256, 1).

The seam sight line: an eye of the 8u lattice at (480, y, 64) (a floor eye) and B's west side
centroid sample (736 - 1/256, y, 40) (bspwalk lifts a sample 1/256u off its face) make a segment
with dz/dx = -3/32 that crosses W's west side (x 512) at z = 61 - 4.6e-5, about 4.9e-4u along
the segment from where it crosses the seam plane: inside the 1e-3u within which bspwalk ties two
entry planes.  It runs through L from x 512 to x 528 (z 61 .. 59.5), leaves through L's nodraw
east side into T and meets B.  Without the cover test bspwalk marks B's west side visible along
it (a clear pair of the face pass); the d1 case is the same tie, with a curved street side.
The mirrored case: the eye (480, 128, 56) and C's west side centroid sample (736 - 1/256, 128, 96)
make a rising segment (dz/dx = 5/32) that crosses x 512 at z = 61 + 7.6e-5 (also 4.9e-4u along it from the seam plane): it enters U where U's
drawn west side and its nodraw bottom (on L) tie, runs through U and leaves through U's nodraw east
side into T.
The seam plane is off the eye lattice (no eye at an odd height at any refinement level): a
segment lying in the plane two one-way brushes share passes between them through the slot their
shrunk copies leave, a different case (seam fillers are only made between two-sided occluders)
that this fixture does not test.

must_hidden (strict): every inner side of T and every side of B and C.  W is solid from the floor
    to the ceiling and every eye is in S, so every segment into T runs through L or U (one along
    the seam line runs into L or U, behind the drawn sides of both).
must_visible: S's inner sides and W's west sides (L's and U's: the spawn room's east wall).
"""
import vmfgen

NAME = "f37_one_way_seam"
DESCRIPTION = ("Two stacked func_detail one-way brushes (nodraw sides facing a store; the lower brush's nodraw top "
               "and the upper brush's nodraw bottom against each other) hide the store, sight lines that cross their "
               "drawn side exactly on the seam line included, falling into the lower brush and rising into the upper "
               "one: a tied nodraw side is an open entry only where open space lies beyond it.")

SEAM_Z = 61.0
EYE = (480.0, 256.0, 64.0)
BLOCK_LO = (736.0, 240.0, 0.0)
BLOCK_HI = (752.0, 272.0, 80.0)
EYE_UP = (480.0, 128.0, 56.0)
BLOCK2_LO = (736.0, 112.0, 80.0)
BLOCK2_HI = (752.0, 144.0, 112.0)


def build(m: vmfgen.Map) -> None:
    # the seam sight line of the docstring: lattice eye -> B's west side centroid (lifted 1/256u)
    sx, sz = BLOCK_LO[0] - 1.0 / 256.0, (BLOCK_LO[2] + BLOCK_HI[2]) / 2.0
    zc = EYE[2] + (sz - EYE[2]) * (512.0 - EYE[0]) / (sx - EYE[0])
    assert abs(zc - SEAM_Z) < 2e-4
    assert SEAM_Z % 2 == 1      # off the eye lattice at every refinement level (8u, 4u, 2u)
    assert EYE[0] % 8 == 0 and EYE[2] % 8 == 0 and 28 < EYE[2] < vmfgen.MAX_EYE_ABOVE_FLOOR
    # it is still inside L where it leaves through L's east side
    assert EYE[2] + (sz - EYE[2]) * (528.0 - EYE[0]) / (sx - EYE[0]) > 0
    # the rising one: lattice eye -> C's west side centroid, just over the seam at x 512, inside U at x 528
    sz2 = (BLOCK2_LO[2] + BLOCK2_HI[2]) / 2.0
    zc2 = EYE_UP[2] + (sz2 - EYE_UP[2]) * (512.0 - EYE_UP[0]) / (sx - EYE_UP[0])
    assert 0 < zc2 - SEAM_Z < 2e-4
    assert EYE_UP[0] % 8 == 0 and EYE_UP[1] % 8 == 0 and EYE_UP[2] % 8 == 0 and 28 < EYE_UP[2] < vmfgen.MAX_EYE_ABOVE_FLOOR
    assert EYE_UP[2] + (sz2 - EYE_UP[2]) * (528.0 - EYE_UP[0]) / (sx - EYE_UP[0]) < 208
    assert BLOCK2_LO[1] < EYE_UP[1] < BLOCK2_HI[1]

    spawn = m.room((0, 0, 0), (512, 512, 192), omit=("east",))
    m.entity("info_player_start", origin=(128, 256, 1), angles="0 0 0")
    store = m.room((528, 0, 0), (784, 512, 192), omit=("west",))
    m.room((-64, -64, -64), (848, 592, 272))               # O: seals the map around the detail wall

    lower = m.box((512, -16, -16), (528, 528, SEAM_Z),
                  face_materials={"east": vmfgen.MAT_NODRAW, "top": vmfgen.MAT_NODRAW})
    upper = m.box((512, -16, SEAM_Z), (528, 528, 208),
                  face_materials={"east": vmfgen.MAT_NODRAW, "bottom": vmfgen.MAT_NODRAW})
    m.brush_entity("func_detail", [lower, upper])
    block = m.box(BLOCK_LO, BLOCK_HI)
    block2 = m.box(BLOCK2_LO, BLOCK2_HI)

    m.expect_visible(spawn.all_inner(), "inner side of the room the player spawns in")
    m.expect_visible(lower.side("west"), "L's drawn west side: the spawn room's east wall below the seam")
    m.expect_visible(upper.side("west"), "U's drawn west side: the spawn room's east wall above the seam")
    m.expect_hidden(store.all_inner(), "the store is behind W, solid from floor to ceiling", strict=True)
    for s in ("west", "east", "north", "south", "top"):
        m.expect_hidden(block.side(s), "B is in the store behind W; its west side is reached only along the L/U "
                        "seam line, into L", strict=True)
        m.expect_hidden(block2.side(s), "C is in the store behind W; its west side is reached only along the L/U "
                        "seam line, into U", strict=True)

    m.expect_reach(spawn.floor_center(0), "spawn room floor: the player spawns on it")
    m.expect_no_reach(store.floor_center(0), "store floor: W is solid")

    m.note("W is two func_detail brushes, both one-way (nodraw east sides); L's nodraw top is under U's nodraw bottom.")

    # verify_expectations.py (#19)
    m.verify_floor(0, 0, 512, 512, 0, "spawn room floor")
