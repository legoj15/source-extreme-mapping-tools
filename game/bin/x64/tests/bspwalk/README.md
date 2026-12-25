# bspwalk fixtures and harness

Ground truth for the native BSP walker rewrite (`docs/bsp_walker_rebuild.md`, issue #10).
Each fixture is a tiny map whose answer is known by construction: a list of brush side
ids that a reachable player **must see** and a list that **no reachable player can see**.
A walker is scored on how many of those it gets wrong.

## Run

```
python make_fixtures.py [--only f03] [--no-verify]   # writes tests/maps/bspwalk/<NAME>.vmf + .expect.json,
                                                    # then runs verify_expectations.py; that rebuilds each
                                                    # fixture module from its declarations and does not read the files
python verify_expectations.py [--only f11] [--mutants] [--quiet] [--jobs N]
python run_bspwalk_tests.py [--fixtures f01,f03] [--walker <exe>] [--tierb-threshold N]
                            [--timeout SEC] [--regen] [--skip-compile] [--jobs N] [--repeat N]
                            [--game <dir>] [--walker-args=--no-side-flip]
```

Everything is relative to this directory's grandparent (`game/bin/x64`). The harness, per fixture:
copies the VMF to `tests/out/bspwalk/<NAME>/`, deletes stale products, runs
`vbsp_lmo.exe -emitsideids`, then `vvis_optix.exe` (CPU path), checks lumps 22/23 and that
every expected side exists in the BSP, runs the walker, scores it. Results:
`tests/out/bspwalk/summary.json` (always written, even when every fixture ERRORs); logs
archived to `tests/out/logs/<timestamp>_bspwalk/`. The default walker is `game/bin/x64/bspwalk.exe`; `--jobs` defaults to 4.

`--game` (and a walker executable path) is resolved to an absolute path first, because the tools
run with `game/bin/x64` as their working directory.

Walker options go through `--walker-args` with `=`, because a value that starts with `-` is
otherwise taken as a harness option: `--walker bspwalk.exe --walker-args=-cpuarcs` (CPU arc
path) or `--walker-args=-arccheck` (GPU and CPU arcs compared; a fixture with unexplained
disagreements ERRORs because the walker exits 1).

A fixture can carry its own walker options (`m.walker_args(...)`, expect.json `walker_args`); the
harness adds them to `--walker-args` for that fixture's main run. Such a fixture also gets a second
walker run with only `--walker-args` (`<NAME>.default.walk.json` / `.walk.out`), scored on its
`default_must_reach` / `default_must_not_reach` points alone. f18, f19, f20, f25 and f31 pass
`-exploits` this way: their main run checks the exploit movement (surfing, pixel walks, uphill
slide climbs) and the second run checks that bspwalk's default (intended movement) does not
reach the exploit-only points.

`-reachslim` (or any option that drops the reach nodes' `verts`) makes every fixture ERROR, even
one with no reach expectation, because the harness checks the nodes on every run. `-vischeck` does
not gate the walker's exit code: its disagreements are only reported, unlike `-arccheck`.

`--repeat N` compiles each fixture once and runs the walker N times on it, scoring every run, to
catch an intermittent crash. A fixture's status is the worst of its runs; the report lists each
bad run, marks a fixture whose runs ended in different statuses (say 14 PASS and 1 ERROR) as
`FLAKY`, labels one whose runs all fail the same way `every run bad` (a deterministic failure, not
a flake), and ends with a `REPEAT` line. Run 1 writes `<NAME>.walk.json` / `<NAME>.walk.out`, run K writes
`<NAME>.rK.walk.json` / `<NAME>.rK.walk.out` (all archived with the logs). Repeats of one fixture run
one after another; `--jobs` still spreads different fixtures over threads.

`--skip-compile` reuses the BSP in the work dir only if the fixture VMF still hashes to the sha1
recorded in `<NAME>.vmf.sha1` at compile time (written after vbsp and vvis both succeed). A changed
VMF, or no record, is an ERROR for that fixture ("stale BSP, recompile").

### Exit codes

| Code | Meaning |
|---|---|
| 0 | every fixture passed |
| 1 | at least one FAIL and no ERROR |
| 2 | any ERROR; or a usage error (unknown fixture name, bad arguments, missing walker or game dir), in which case nothing ran |

`make_fixtures.py` exits 0 when every claim verified (or with `--no-verify`), 1 when a claim failed
verification, 2 on a usage error (an unknown `--only` id, nothing written) or when numpy is missing
(the files are already written, unverified). `verify_expectations.py` uses the same three codes. An
unexpected exception inside one fixture's run is reported as that fixture's ERROR (text and traceback
in `summary.json`) and never stops the others.

## Scoring

A side's tier is the weakest of the BSP faces that carry its id (`visible` beats `B` beats `A`).

| Outcome | Meaning |
|---|---|
| FAIL | a `must_visible` side is tier A (a proof was claimed and it is wrong), or more than `--tierb-threshold` `must_visible` sides are tier B, or a `must_hidden` side marked `"strict": true` is classed visible or `cubemap_only`, or a `must_visible` side is classed `cubemap_only` (a player sees it), or a `must_cubemap_only` side (#149: only an `env_cubemap` viewpoint sees it) is classed anything else |
| reported | any other `must_hidden` side classed visible: savings missed, never fails |
| ERROR | compile/leak/lump/walker problem (including vbsp exiting non-zero, vbsp deleting a static prop, or the walker crashing; a Windows crash code such as `0xC0000005` is printed in hex); malformed walker JSON (root not an object, `faces` not a list, a face listed twice, a missing or malformed `reach`); an `expect.json` entry without an integer `side` or a reach entry without a 3-number `point`; an expected side with no BSP face; a `must_visible` and a `must_hidden` side merged into one BSP face (the last two are fixture defects) |

Reach is scored separately from the face tiers, on `must_reach` / `must_not_reach` feet points.
A point is on a node when it is within 0.5u of the node's polygon in XY and within 2u of the
node's plane in z. A fixture with `walker_args` is also scored on its second run's
`default_must_reach` / `default_must_not_reach` points, by the same rules; a miss there FAILs the
fixture. The report's `default` column shows that run's reach ok/total and no-reach ok/total.

| Reach outcome | Meaning |
|---|---|
| FAIL | a `must_reach` point is on no reached node, or a `must_not_reach` point is on a reached node |
| ERROR | the walker's JSON has no `reach` object at all (bspwalk writes one on every walking run; `-nowalk`, an old exe or a regression drops it), even for a fixture with no reach expectations |

Cubemap verdicts (`m.expect_cubemap(origin, status, props=False, why="")`, expect.json `cubemaps`) are
scored against the walker's `cubemaps.list`: an entry matches by origin within 1u (lump 42 origins are whole
numbers; use integers). A fixture with no `expect_cubemap` needs nothing from the walker.

| Cubemap outcome | Meaning |
|---|---|
| FAIL | no walker entry within 1u of the origin (an old exe, a run with no eye volume, a lost cubemap), or its `status` is not the expected `ok` / `solid` / `nodraw`, or it has static prop warnings (a non-empty `props`) when none were expected or none when one was |

## Walker JSON contract

```
{"walker": "bspwalk", "milestone": N, "bsp": "...", "profile": {...},
 "counts": {...}, "skipped": {...}, "reach": {...}, "cubemaps": {...}, "eyes": {...}, "vis": {...},
 "timings_s": {...},
 "faces": [{"face": 12, "sideids": [31], "tier": "A" | "B" | "visible", "reason": "pvs"}]}
```

The harness requires `walker` (a string), `faces` and `reach`; the other keys are run statistics
(`counts` and `skipped` are the collision counts, `timings_s` the stage timings; `reach`, `cubemaps`, `eyes`
and `vis` are absent on a `-nowalk` / `-novis` run). Optional extras appear only when asked for:
`verify_failures`, `checkprops_mismatches`.

`cubemaps` (written whenever the eye volume was built) judges every env_cubemap: `{"count", "near_z",
"rays_per_face", "nodraw_min_rays", "kept_all", "disqualified_solid", "disqualified_nodraw",
"prop_warnings" (kept cubemaps whose near cube overlaps a static prop), "props_unloadable", "brushes_unbuilt",
"check_s", "list": [{"index", "origin", "status": "ok" | "solid" | "nodraw", "reason": "solid_leaf" |
"brush" | "nodraw" | "", "brush", "rays", "nodraw_rays", "nodraw_point" (or null), "props": [{"model",
"static_index", "hull_box" (the .mdl hull box stands in for a missing .phy)}]}]}`. Only `ok` ones are viewpoint eyes. The harness reads `list` only.

`face` is a BSP face index; `sideids` must equal the BSP's lump 22/23 entry for that face
(the harness checks). Faces not listed are visible. Tier A = proven hidden (PVS); tier B =
ray-sampled hidden. `reason` is one of `pvs` (tier A), `rays` (tier B), or for a visible face
`fan` (hit by an eye fan ray), `ray` (a clear face-to-eye ray), `mirror` (a clear ray through a
reflective face), `brush_entity` (a brush entity face, not evaluated), `no_tierb` (`-notierb`
run), `no_eye` (no ray test possible) or `solid_view` (kept for a camera inside a solid brush that sees
it). The harness does not read `reason`.

The harness runs the walker from `game/bin/x64` with absolute paths (change it here and in
`run_walker()` together); shortened to relative paths here:

```
bspwalk.exe tests/out/bspwalk/f03_crouchjump_ledges/f03_crouchjump_ledges.bsp
            -game "<game dir>" -out tests/out/bspwalk/f03_crouchjump_ledges/f03_crouchjump_ledges.walk.json
            [extra --walker-args words]
```

`bspwalk.exe` also writes a `reach` object (its full shape is in `docs/bsp_walker_rebuild.md`).
The harness reads only `reach.nodes`:

```
"reach": {"nodes": [{"id": 0, "reached": true, "plane": [nx, ny, nz, d],
                     "verts": [[x, y, z], ...]}, ...], ...}
```

`plane` is `n . p = d` with `nz > 0`; `verts` is the walkable polygon (feet points).

## Fixtures

| id | file | mechanic |
|---|---|---|
| f01 | `f01_void_room` | Spawn room with two sealed void rooms (east and above) that share no opening. |
| f02 | `f02_offgrid_corridor` | 32.5u off-grid L-shaped corridor from a spawn room to a far room, plus a sealed room off the far room. |
| f03 | `f03_crouchjump_ledges` | Ledge at 48u reachable only by a duck-jump, ledge at 112u unreachable; each carries a hut whose interior is visible only from the ledge. |
| f04 | `f04_running_jump_gap` | Platform across a 96u gap (running jump) and across a 1280u gap (impossible); each carries a hut whose interior is visible only from the platform. |
| f05 | `f05_prop_crates` | Hut on an 80u ledge reachable only by climbing a static 40u block prop; control hut on a 176u ledge too high even from its block. |
| f06 | `f06_disp_hill` | Displacement hill (128u rise, slope normal z >= 0.8) with a hut on the summit whose doorway faces away from the valley; the hut is visible only from the hill. |
| f07 | `f07_closed_door` | Spawn room, a room behind a closed func_door (openable, so visible), and a sealed void room beside it. |
| f08 | `f08_teleport_room` | Rooms reachable only through trigger_teleport (one directly, one by chaining two teleports) and a sealed room whose teleport destination nobody targets. |
| f09 | `f09_water_ladder` | Room reachable only through a flooded passage (dry twin is a trap) and a ledge reachable only by a func_useableladder (ladderless twin is unreachable). |
| f10 | `f10_jump_apex_wall_top` | Up-facing faces at 72u (visible only at the apex of a jump) and 128u (never): wall tops, niche floors and the floor behind a 72u wall. |
| f11 | `f11_slit_view` | 1024x1024 hall in an unreachable room seen only through a 4u x 16u-deep slit; side walls and back faces provably hidden. |
| f12 | `f12_chainlink_fence` | Chain-link prop_static fence spanning a room; an alcove and a hut behind it are visible through the fence, the hut interior is not. |
| f13 | `f13_skybox_facade` | 3D skybox (sky_camera scale 16) in a sealed room holding a building facade; faces toward the mapped eyes visible, backs and a decoy hut hidden. |
| f14 | `f14_train_and_push` | Ledge reachable only by riding a func_tracktrain, ledge reachable only via a trigger_push, and an equally high ledge with neither; each carries a hut. |
| f15 | `f15_physics_crate` | Hut on an 80u balcony reachable only by climbing a prop_physics crate at its spawn origin; control hut on a 192u balcony that is out of reach. |
| f16 | `f16_reflection_cubemap` | A ledge underside seen only in expensive-water reflection, and a sealed room seen only from its env_cubemap; a decoy hut and a plain void room stay hidden. |
| f17 | `f17_reflection_pvs` | A recess no eye cluster's PVS holds, seen only in a water reflection through a window tube: tier A must add the visible water's clusters to the eye clusters (without that rule bspwalk claims the recess wall tier A and FAILs). |
| f18 | `f18_surf_ramp` | A platform reached only by surfing up a steep ramp and off its top edge (#24), and a control platform above every surf flight; each carries a hut whose interior faces away from the ramp. |
| f19 | `f19_surf_trigger` | A trigger_teleport above a surf ramp's top edge, crossed only by a surf flight off the ramp (#26), and a control teleport above every surf flight; each sends the player into a sealed room. |
| f20 | `f20_surf_flight_eyes` | A room seen only from the apex of a surf flight, through a slot no node eye can see through (#26); a control room behind a slot above every flight. |
| f21 | `f21_dead_eye_slot` | A low hall behind a 16u-tall floor-level slot (z 8..24): its ceiling is visible only from a dead player's view (14..28u over the floor, #27), its floor from any eye looking down the slot. |
| f22 | `f22_cubemap_rules` | env_cubemaps in a pillar, 3u from a wall and in a func_detail are dropped as viewpoints, one looking at a toolsnodraw face too (#82); one inside a static prop and one beside flush (buried) nodraw sides stay viewpoints. Scored with `expect_cubemap`. |
| f23 | `f23_viewpoint_in_solid` | A point_camera inside a wall brush (#76; an env_cubemap there is dropped by #82 before it is a viewpoint): the faces it sees stay visible (a sealed room beyond the wall, a hut seen through a doorway only it looks into), while a face behind it, a face in front of it that a block hides from it, and a roof no eye is above stay hidden; the hidden sides are strict, so a walker that gives up on the whole map FAILs. |
| f24 | `f24_one_way_wall` | A wall of world brushes whose far side is nodraw, open to a store room behind it (#77): a block in the store's corner, out of the wall window's reach, must stay hidden (strict), while the store's back wall and a pillar seen through the window stay visible. A walker that drops such a brush as an occluder FAILs. |
| f25 | `f25_pixel_walk` | A platform reached only along a 0.5u ledge on a wall (a pixel walk, reached only with `-exploits`), and a crouch tunnel whose floor is crossed by a 0.5u trim strip that the default walk must still cross. |
| f26 | `f26_seam_wall` | A func_detail wall of abutting brushes (two meeting on a plane, four meeting along a line) and a block standing against a low wall hide the boxes behind them, sight lines along the seams included (#33, #40, strict); a pillar seen through a real 1u slot in the same wall stays visible. |
| f27 | `f27_disp_water_mirror` | f16's ledge underside over a water displacement instead of a water brush (#78): the displacement is no fog volume, so it shows the reflection the engine renders about the pool's surface plane through its own footprint; the underside is seen only that way. A strict control (a face only a water side's plane would mirror into view) stays hidden. |
| f28 | `f28_push_stand_eye` | A shelf top above every crouch eye of a trigger_push's flights but below the standing eye of the flight that walks into the push column (#42): an arc that starts on the player's feet (no duck-jump lift) may be flown standing, so it gets the standing-eye curve. Default mode. |
| f29 | `f29_fall_around_wall_end` | A shelf top seen only from the high air of a pocket that a fall off a ledge reaches only by curving round a wall end (#38 guard): the fall columns, now kept to the launch's own air (BSP leaf components), must still raise the pocket. Default mode. |
| f30 | `f30_sky_occluder_in_slab` | A 3D skybox (scale 16) whose mapped eye slab holds a skybox wall (#39 stage D): a face seen only through a 1/32u hole from mapped eyes strictly inside the slab, between the hole and that wall, must stay visible (the eye shell alone would drop those eyes); its back is hidden. |
| f31 | `f31_slide_staircase` | A platform reached only up a staircase of steep wedges, each step an uphill slide climb (#77, `-exploits` only): the default run tracks each slide's slide top, gains no height along the chain and keeps the hall floor. |
| f32 | `f32_fall_wall_flood` | Two chambers, each a ledge and a wall too tall to fly over, with the air meeting over the wall and round its far end (#38): a block top beyond the wall that only fall columns raised there see must stay hidden (strict), and in the twin, whose wall has a slot a fall off the ledge flies through, it must stay visible. The fall flood follows the air from the ledge only as high and as far as the fall allows. Default mode. |
| f33 | `f33_cubemap_only` | A player room with a cubemap, a sealed chamber that only its own `env_cubemap` sees (with a block whose far sides nothing sees), a sealed chamber that only a `point_camera` sees, and a sealed void (#149): the cubemap chamber and the block's near sides must come out `cubemap_only`, the camera chamber visible (a camera's view is shown to the player), the block's far sides and the void hidden. f16 and f22 carry the same class for their cubemap-only rooms. |
| f34 | `f34_hint_cluster_inside_eyes` | The spawn room with two hint boxes floating inside the eye volume (#142): the leaf inside each is a cluster with no shell sample, so the tile generator's cluster rule has to add one, the first dropped lattice height in it. A column's run of dropped heights enters the mid box on its way up and starts in the low one, the two cases of the rule's candidates along a line. It is there for `-eyeverify` (`run_bspwalk_cache_tests.py`): no other fixture and no test map makes the rule add a sample. All six room sides stay visible. |
| f35 | `f35_plain_jump_low_ceiling` | An east platform across a 96u pit under a 90u ceiling, reached only by a plain (unlifted) jump arc (#115): every lifted duck-jump twin's crouched hull tops out at 93.33u and is ceiling-blocked, so the pair's kept arc is the plain one and only it lands across the pit (a standing jump cannot cross, a running jump cut short by the ceiling can). The "only" is not in the expectations themselves (a reach point passes by any arc): it was checked by removing the plain arc from `ComboArcs`, which leaves the platform unreached. It does not exercise the plain arc's standing eye curve: #115 item 8 found that the air over a pit has fall-column eyes to the same height, so no face depends on that curve. Default mode. |
| f36 | `f36_cubemap_in_solid` | f23's map with an `env_cubemap` inside the wall brush instead of the `point_camera`, run with `-keepcubemaps` (#82 keeps it a viewpoint; #177 item 2): every side only that cubemap sees (the sealed room beyond the wall, the screen in it, the hut wall through the doorway only it looks into, the hut's east outer side across the gap) must come out `cubemap_only`, not visible, while the sides the player sees stay visible and f23's strict hidden sides stay hidden. The walker must also report the in-brush cubemap `ok` (`-keepcubemaps` skips the disqualifying rules). |
| f37 | `f37_one_way_seam` | A func_detail wall of two stacked one-way brushes (nodraw sides facing a store; the lower brush's nodraw top and the upper brush's nodraw bottom against each other) between the spawn room and a store (#77, d1_trainstation_02's storefront): one lattice eye's segment to block B in the store crosses the wall's drawn side 4.6e-5u under the seam line, entering the lower brush where its drawn side and its covered nodraw top tie, and another's to block C crosses it 7.6e-5u over the seam line, rising into the upper brush where its drawn side and its covered nodraw bottom tie. The store and both blocks must stay hidden (strict). It FAILs on 730664a1 (nine sides: B's 131 and 135, C's 138, 139 and 142 and store walls 48, 64 and 67 by face-pass rays through the seam, store wall 54 by the fan), and with the face-pass rule fixed but the fan's drawn flags not (side 54, by the fan); the seam plane is off the eye lattice, since a segment lying in it passes through the slot two one-way brushes leave (not fixed). |
| f38 | `f38_one_way_slot` | A func_detail one-way brush (nodraw top and east side, facing a store) whose top a second brush covers except for a 1/64u slot along its drawn west edge (#77): one lattice eye's segment to block B in the store crosses the west side 6.8e-5u over the top's plane and the top 3.5e-4u inside the slot, so the drawn side and the open nodraw top tie. B's west side must stay visible (the engine shows it: no face on the nodraw top, inside the brush or on its nodraw east side). It FAILs on 6179f41c (side 131 tier B: its cover probe stood 1/32u in from the edge, inside the cover), and with the cover test counting a point at the covering brush's edge as open f37 FAILs instead (sides 64, 135, 139 and 142: sight lines along the seam line). L is left out of `verify_expectations.py`, which has no one-way model. |
| f39 | `f39_mirror_behind_nodraw` | A block seen only in a water reflection through a structural nodraw wall (#140): VVIS takes the wall for solid, so the water's PVS does not hold the block, but the player's does and the engine draws the reflection with the player's. A walker that skips a face-mirror pair on the water's PVS alone hides the block and FAILs; f17 is the other half (a face only the water's PVS holds). |

## Verifying the expectations (#19)

`verify_expectations.py` checks every claim by brute force, independently of any walker: it
builds the fixture's `vmfgen.Map`, takes the eye regions the fixture declares, and tests
segments from a lattice of eyes to a grid of points on each expected side against the map's
own solids (func_detail occludes; playerclip, water, other brush entities, displaced solids and
props do not). A segment that runs where solids meet (in the plane two of them share, or along
the line where four meet) goes through the wall and is blocked; one that only grazes an exposed
side is clear. A
must_visible claim needs one clear front-facing segment from an exact eye (directly, through a
declared mirror, or from a viewpoint); a must_hidden claim needs none from any eye. Lattice eyes
whose crouched hull would overlap a player-solid solid are dropped, so a declaration can be a
whole floor. A floor's lattice also holds the ends inset 16u (half a hull; flush to a wall) and the
standing eye, and a dead player's view (14u over the floor up to the crouch eye) over each spot a
crouched hull fits, because bspwalk adds that layer over every reached floor (#27). A viewpoint inside
a solid does not see that solid (the game draws from there with the solid's sides facing away), so
its segments skip every solid that holds it (f23). `--mutants` runs wrong variants (an eye inside
f01's void room or f11's hall, f16 without its cubemap or mirror, f13 without its sky mapping, f21
without the dead-eye layer, f23 with its camera's own wall in the way) that must each fail. A fixture that
declares no eyes is reported and skipped. It needs numpy; fixtures run in parallel (`--jobs`).

Declarations (never written to the VMF):

| Call | Meaning |
|---|---|
| `m.verify_floor(x0, y0, x1, y1, z, why, role="exact")` | a reachable floor rectangle: eyes 28 to 85.33 above it, and a dead view 14 to 28 above it |
| `m.verify_eye_box(mins, maxs, why, role="exact")` | a box of eye points (swimming, climbing, falling, riding) |
| `m.verify_viewpoint(p, why)` | a camera the map renders from (env_cubemap) |
| `m.verify_sky(origin, scale)` | 3D skybox: each eye E also at origin + E / scale |
| `m.verify_mirror(z, x0, y0, x1, y1, why)` | a horizontal reflective surface facing up |
| `m.verify_skip_solid(solid)` | a world solid that neither occludes nor blocks |

`role="exact"` regions hold only real eye positions and are used for both kinds of claim;
`role="hidden"` regions may be supersets (a train ride's sweep, a push column) and are used only
to look for counterexamples to must_hidden.

## Add a fixture

Create `fixtures/fNN_slug.py` (the stem must match `NAME`). Nothing else registers it.

```python
import vmfgen
NAME = "f05_crate_stairs"
DESCRIPTION = "one line for expect.json"

def build(m: vmfgen.Map) -> None:
    room = m.room((0, 0, 0), (512, 512, 192))              # INTERIOR bounds; shell built outside
    m.entity("info_player_start", origin=room.floor_center())   # one spawn is required
    m.expect_visible(room.all_inner(), "player stands in it")
    m.expect_hidden(other_room.all_inner(), "sealed")
```

`vmfgen` quick reference (full docstrings in `vmfgen.py`):

| Call | Returns |
|---|---|
| `Map(name, description, skyname)` | built for you by `make_fixtures` |
| `m.box(mins, maxs, material, tag, face_materials)` | `Solid`; `.side('top'/'bottom'/'north'/'south'/'east'/'west')` -> side id |
| `m.room(mins, maxs, wall=16, openings=[(face, rect)], omit=(), floor=True, ceiling=True, marker=False)` | `Room`; `.inner(face)`, `.inner_all(face)`, `.all_inner()`, `.outer(face)`, `.floor_center()` |
| `m.convex(vertices)`, `m.brush_from_planes(planes)`, `m.wedge(mins, maxs, high='east')` | `Solid` (ramps/wedges; slanted side named `slope` on a wedge) |
| `m.displace(solid, 'top', power=3, heights=f(u, v))` | the displacement `Side` (u along +x, v along +y on a top side) |
| `m.entity(classname, origin, **keys)`, `m.brush_entity(classname, solids, **keys)` | `Entity`; brush-entity solids leave the world |
| `m.marker(origin)` | an `info_target` that keeps a sealed region from being filled |
| `m.expect_visible(side_or_ids, why)`, `m.expect_hidden(..., strict=False)` | accept an id, a `Side`, or any iterable; `strict=True` makes a missed hidden side FAIL (only for sides every correct walker hides: a sealed room, or no eye in front) |
| `m.expect_reach((x, y, z), why)`, `m.expect_no_reach(...)` | a feet point the walker must (must not) reach; written as `must_reach` / `must_not_reach` |
| `m.walker_args("-exploits", ...)` | walker options for this fixture's main run; written as `walker_args` |
| `m.expect_reach_default(...)`, `m.expect_no_reach_default(...)` | a feet point the second run (without `walker_args`) must (must not) reach; `default_must_reach` / `default_must_not_reach`; needs `walker_args` |
| `m.expect_cubemap((x, y, z), "ok" \| "solid" \| "nodraw", props=False, why="")` | the walker's verdict on an env_cubemap (whole-number origin) and whether it warns of a static prop; written as `cubemaps` |
| `m.verify_floor(...)`, `m.verify_eye_box(...)`, ... | eye regions for `verify_expectations.py` (above); declare them for every new fixture |

Room opening rectangles are in world coordinates of the two in-plane axes: `east/west` is
`(ymin, ymax, zmin, zmax)`, `north/south` is `(xmin, xmax, zmin, zmax)`, `floor/ceiling` is
`(xmin, xmax, ymin, ymax)`. Coordinates must be multiples of 1/64 (7.25 is fine).

### Traps (each is real; the harness reports them as ERROR)

- **A sealed region with no entity is filled solid by VBSP and its faces vanish.** Use
  `marker=True` (verified: a bare sealed room produced 0 faces). Entities at origin `0 0 0` are
  ignored by the flood, so `m.entity` refuses that origin. `env_cubemap` does NOT count as an
  entity here: VBSP converts it to cubemap data before the flood, so a room whose only entity is
  an `env_cubemap` is still filled. Add a marker.
- **A model without `allowstatic` cannot be a `prop_static`.** `models/props_junk/wood_crate001a.mdl`
  and others whose `prop_data` block lacks `allowstatic 1` are deleted by VBSP with "must be used on
  a dynamic entity ... Deleted" while the compile still succeeds. The harness scans the VBSP output
  for that and ERRORs the fixture. Use a static-legal model (f05 uses the stove) or a `prop_physics`
  (f15 uses the crate).
- **Coplanar same-material neighbours merge into one BSP face.** Never let a must-visible and a
  must-hidden side touch on one plane with one material.
- **Leaks:** every fixture must be sealed. A leaked map writes no BSP.
- Reach/margin numbers: use `vmfgen.CROUCH_JUMP_FEET` (57), `STAND_JUMP_FEET` (21), `MAX_EYE_ABOVE_FLOOR`
  (~85), `jump_gap_reach(speed)`, `INTENDED_AIR_SPEED` (400, the default arc speed), `MAX_AIR_SPEED`
  (640, with `-exploits`), `MIN_LEDGE_WIDTH` (1), and assert your margins in `build()` so they are
  checked on every run. These mirror `bspwalk_profiles.txt`'s hl2 values; change both together.
- Prefer the **hut trick** for certainty (f03, f04): a closed box with one doorway in the wall that
  faces away from where the forbidden eyes are. Every segment from those eyes into the box crosses
  its shell, so the interior is provably hidden, with no grazing-angle sight lines to argue about.
  A face that only faces upward (a roof top) is provably hidden from any eye below its plane.
