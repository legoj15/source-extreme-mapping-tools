"""
f38 -- a one-way brush seen into through a 1/64u slot over its nodraw top, on its edge (#77).

A one-way brush's nodraw top that another brush covers is not an open entry: a sight line that
reaches it on the edge it shares with the brush's drawn side came down the seam between the two
brushes (f37).  Where the cover stops short of that edge, the strip between is open, and a sight
line that comes over the edge into that strip enters the brush through its nodraw top: the engine
draws no face there, nor inside the brush, nor on its nodraw far side, and shows what is behind.
The first form of the cover test looked for the cover 1/32u out from the top and 1/32u in from
the edge, so a cover that starts closer to the edge than that (here 1/64u) read as covering the
edge and the sight line as blocked.  The test now takes the point where the segment crosses the
top, inside the top's face, and looks 1e-4u out from it.

W is func_detail, so VVIS sees through it and the store is in the spawn room's PVS: tier A
cannot hide it and the face pass decides.  An outer shell seals the map, since detail does not.

Geometry (x east, y north, z up; interior bounds, 16u walls):
    S  spawn room   x 0..512    y 0..512   z 0..192   east wall omitted (W closes it)
    W  wall, func_detail:
         L  lower   x 512..528         y -16..528  z -16..61   east side and top nodraw
         C  cover   x 512+1/64..528    y -16..528  z 61..208   east side and bottom nodraw (on L)
       The slot between: x 512..512+1/64 over L's top, open to the spawn room.
    T  store        x 528..784  y 0..512   z 0..192   west wall omitted (W)
    B  block in T   x 744..752  y 252..260 z 12..18.859375   its west side faces W
    O  outer shell, interior x -64..848  y -64..592  z -64..272, around everything.
    info_player_start at (128, 256, 1).

The edge sight line: the eye of the 8u lattice at (456, 256, 72) (a jump eye) and B's west side
centroid sample (744 - 1/256, 256, 15.4296875) (bspwalk lifts a sample 1/256u off its face) make
a segment with dz/dx about -0.196 that crosses W's west plane (x 512) at z = 61 + 6.8e-5 and L's
top at x = 512 + 3.5e-4, 3.5e-4u along the segment: inside the 1e-3u within which bspwalk ties
two entry planes, and inside the slot.  It runs through L from its top to x 528 (z 57.9), leaves
through L's nodraw east side into T and meets B.  bspwalk at 6179f41c hid B's west side (its
cover probe at x 512 + 1/32 lands in C).  Other segments into the slot, from other eyes or to
B's other samples, enter L's top away from the edge (no tie: open at 6179f41c too); with B this
small and the slot this thin, none reaches B's west side.

must_visible: S's inner sides, L's and C's west sides (C's through the slot) and B's west side.
"""
import vmfgen

NAME = "f38_one_way_slot"
DESCRIPTION = ("A func_detail one-way brush (nodraw top and east side, facing a store) whose top a second brush "
               "covers except for a 1/64u slot along its drawn west edge: a sight line over that edge into the "
               "slot enters through the open nodraw top and sees a block in the store.")

TOP_Z = 61.0
SLOT = 1.0 / 64.0
EYE = (456.0, 256.0, 72.0)
BLOCK_LO = (744.0, 252.0, 12.0)
BLOCK_HI = (752.0, 260.0, 18.859375)


def build(m: vmfgen.Map) -> None:
    # the edge sight line of the docstring: lattice eye -> B's west side centroid (lifted 1/256u)
    sx, sz = BLOCK_LO[0] - 1.0 / 256.0, (BLOCK_LO[2] + BLOCK_HI[2]) / 2.0
    slope = (EYE[2] - sz) / (sx - EYE[0])
    z512 = EYE[2] - slope * (512.0 - EYE[0])
    x_top = 512.0 + (z512 - TOP_Z) / slope
    assert 0 < z512 - TOP_Z and ( x_top - 512.0 ) * ( 1 + slope * slope ) ** 0.5 < 5e-4    # tied, over the edge
    assert x_top < 512.0 + SLOT - 1e-3                                                     # in the slot
    assert EYE[0] % 8 == 0 and EYE[1] % 8 == 0 and EYE[2] % 8 == 0 and 28 < EYE[2] < vmfgen.MAX_EYE_ABOVE_FLOOR
    assert EYE[2] - slope * (528.0 - EYE[0]) > 0                                           # still in L at x 528
    assert BLOCK_LO[1] < EYE[1] < BLOCK_HI[1]

    spawn = m.room((0, 0, 0), (512, 512, 192), omit=("east",))
    m.entity("info_player_start", origin=(128, 256, 1), angles="0 0 0")
    m.room((528, 0, 0), (784, 512, 192), omit=("west",))
    m.room((-64, -64, -64), (848, 592, 272))               # O: seals the map around the detail wall

    lower = m.box((512, -16, -16), (528, 528, TOP_Z),
                  face_materials={"east": vmfgen.MAT_NODRAW, "top": vmfgen.MAT_NODRAW})
    cover = m.box((512 + SLOT, -16, TOP_Z), (528, 528, 208),
                  face_materials={"east": vmfgen.MAT_NODRAW, "bottom": vmfgen.MAT_NODRAW})
    m.brush_entity("func_detail", [lower, cover])
    block = m.box(BLOCK_LO, BLOCK_HI)

    m.expect_visible(spawn.all_inner(), "inner side of the room the player spawns in")
    m.expect_visible(lower.side("west"), "L's drawn west side: the spawn room's east wall below the slot")
    m.expect_visible(cover.side("west"), "C's drawn west side, seen through the slot")
    m.expect_visible(block.side("west"), "B's west side: seen over L's west edge, through the slot and L's open "
                     "nodraw top, through L and out of its nodraw east side")

    m.expect_reach(spawn.floor_center(0), "spawn room floor: the player spawns on it")

    m.note("W is two func_detail brushes, both one-way (nodraw east sides); C stops 1/64u short of L's west edge.")

    # verify_expectations.py (#19).  The verifier has no one-way model (every world solid hides what
    # is behind it), so L, which hides nothing seen through its open nodraw top, is left out of it.
    m.verify_floor(0, 0, 512, 512, 0, "spawn room floor")
    m.verify_skip_solid(lower)
