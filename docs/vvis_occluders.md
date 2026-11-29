# vvis -occluders: detail faces and displacements cut sight lines (#98)

`vvis_optix -occluders -game <dir>` lets drawn, opaque world geometry that the portal flow cannot see (func_detail faces and displacements) drop a sight line through a chain of portals. Off by default; without the flag the visibility lump is byte-identical to the build before it. The code is `src/utils/vvis/occluders.cpp` (header comment: the proofs in short), hooked into both flows. `-occluderdump <file>` writes the faces it used, for the soundness check.

## Rules

A face is an occluder when all of these hold:

- It belongs to the world model and is listed in a non-solid leaf (the BSP's leaf face lists, which are what the engine draws in that leaf). func_detail faces are world faces; other brush entities (doors, func_brush, breakables) are separate models and never count, nor do props.
- The material classifier (`ClassifyMaterial` and its table `s_MatRules`, first matching rule wins) says opaque. It reads the texinfo flags and the VMT, through the game's file system with the map's pak first (`-game` is mandatory with `-occluders`). Not an occluder: texinfo nodraw, sky, translucent, warp, hint or skip, trigger; a VMT that is missing or does not parse (counted and warned once, like bspwalk's "N material file(s) could not be read"); `%compilenodraw` or `$no_draw`, `%compilewater`/`slime`/`fog`, `%compilesky`/`2dsky`, `%compiletrigger`, `%compileclip`/`playerclip`/`npcclip`, `%compilehint`/`skip`, `%compileinvisible`, `%compileorigin`/`areaportal`/`occluder`/`blocklight`; a shader with "water" in its name; `$translucent`, `$alphatest`, `$additive`, `$alpha` below 1, `$vertexalpha`, `$distancealpha`, `$decal`, a proxy that writes alpha; any shader outside LightmappedGeneric, WorldVertexTransition, Lightmapped_4WayBlend, WorldTwoTextureBlend, UnlitGeneric, VertexLitGeneric (with `SDK_` and `_DX9`/`_DX8`/`_HDR_DX9`/`_DX6` stripped), so Refract, UnlitTwoTexture, LightmappedReflective and custom shaders are out. A key counts wherever it appears in the material (fallback and conditional blocks, a patch's include and its insert/replace blocks): when in doubt, the face is out.
- `$nocull` makes an opaque face block from both sides; otherwise only from its front. A blend displacement (WorldVertexTransition) is opaque unless a flag above appears for either texture.
- The front of a face is the normal of `dplanes[dface.planenum]`. VBSP writes the odd plane of a pair for a face that faces the negative way, and `dface.side` only repeats `planenum & 1`: flipping on `side` again reverses every such face (the first fixture run found this; VRAD reads the plane the same way).

Displacements: a displacement face is an occluder when its material is, and it is used as a heightfield only when every vertex moves along the base face's normal ("up"; sideways offset at most 0.01). Coplanar displacements sewn edge to edge (shared corners, equal heights along the edge) form one surface; overlapping quads leave a group as single members.

## Where the test runs

When the flow is about to add a target window T (a portal out of the current cluster, after the separator clips) it calls `Occluders_Block(cluster, S, W, T)` and, if that says blocked, neither marks T nor flows past it. S is the source window (the clipped base portal), W the window on the portal the chain entered the cluster by (S itself on the first step). Default flow: `MTFlowEnter` in `flow.cpp`. Merged-window flow (`-mergeflow`): `U2Worker::Flow` and the first step in `Run` in `mergeflow.cpp`. The test reads only tables built once in `Occluders_Init` and its own thread-local scratch, so the result is the same at any thread count.

## Why both directions

`CompressAndCrosscheckClusterVis` keeps a pair only when each cluster's row has the other. A back face does not block, so a test that only proved A-to-B blocked could drop B from A's row while B sees A through the back of the same face, and the cross-check would then remove the pair from B's row too: a hole. So a line counts as blocked only when it is blocked going each way (for a solid detail wall: the near face one way, the far face the other). Each row then contains {B : some line between A and B is not blocked both ways}, which is symmetric and holds everything either cluster can see of the other.

## Planar proof

A line the player can see along crosses S, then W, then T; the flow's windows contain every such crossing. Let O be a component (coplanar faces drawn on the same side, joined where their edges overlap) in plane P with front normal n. If S and W lie in front of P and T behind it (by EPS_SIDE 0.05), each such line crosses P once, between W and T, from front to back, at a point on a segment from S to T and on a segment from W to T: inside C = (conv(S u T) n P) n (conv(W u T) n P). conv(X u Y) n P, for X in front and Y behind, is the hull of the points where the segments between their vertices cross P (the polytope's edges that cross P join a front vertex to a back one). When the cluster is a single leaf L, the crossing is also inside L, because the line runs from W to T inside L. If C lies inside O, the line meets O from the front: blocked that way. The other way needs some component with T in front and S, W behind.

C inside O without polygon booleans: O's outline is the face edges no other face of O shares (collinear edges going opposite ways cancel where they overlap; lines bucketed with EPS_LINE 1e-3). If no outline edge comes within EPS_COVER 0.1 of C and one point of C (its centroid) lies in a face of O, all of C is inside O: C is connected and crosses no outline. The margin is inward: a gap thinner than 0.1 still keeps the pair. Outline edges on a bounding plane of L, with O on L's side (EPS_WALL 2e-3), are skipped when C was clipped to L: C cannot cross them without leaving L, and that is what lets a detail wall cut flush to a hall's structural walls block. This is the one tolerance on the unsafe side: a crack narrower than 0.002 between a face edge and a leaf wall counts as closed. It exists because a face cut flush to a wall ends on the wall plane only up to float rounding of the BSP vertices. A face whose vertices are more than EPS_FLAT 1e-4 off its plane is tested over the slab its vertices span (C is the projection of conv n slab), with no leaf clip.

## Heightfield proof

For a displacement group (a continuous surface over the union of its quads, drawn on its upper side): if the projection of conv(S u T) onto the base plane lies inside that union (outline test as above), S and T lie above the surface, and some plane Q that contains "up" and separates S from T meets conv(S u T) only under the surface, then every segment from S to T starts above the surface, is under it at Q, and stays over the union in between; height minus surface height is continuous along it, so it meets the surface coming down: from the front. The same from T. So it is blocked both ways. "Above" and "under" bound the surface per grid cell by the cell's highest and lowest corner (EPS_H 0.1), which holds for either triangulation of a cell. Candidate planes Q: seven fixed fractions (0.5, 0.25, 0.75, 0.125, 0.375, 0.625, 0.875) of the gap between S and T along the projected direction, and the plane through the highest grid point inside the projection. The test is tried with S and again with W in place of S (W is on the line after S).

Displacement faces are not in the leaf face lists, so a group is listed for each cluster whose leaf bounds its members' bounds touch.

On real maps the heightfield test fires rarely: VBSP removes the displacement brush, the slab under the terrain is part of the empty leaf above it, and the void under a hill usually joins the two valleys' undergrounds, so S or T is not above the surface. The fixture's displacement brush sits in the solid floor for that reason.

## Checks

- `game/bin/x64/tests/vvis_sightline/run_sightline_tests.py` runs the maps of `occluder_fixtures.py` (compiled with `vbsp_lmo` from `--bin`): a func_detail wall that closes a hall (also cut flush to the hall), a wall with a 32-unit slot to one side, a glass wall, a displacement ridge between two valleys, a low ridge. Per map: the far pair is visible without `-occluders`, removed (wall, flush wall, ridge) or kept (slot, glass, low ridge) with it, the lump is byte-identical at `-threads 1`, `-mergeflow` gives the same verdict, and the soundness check passes.
- `.agents/scripts/vvis_occluder_check.py --base A.bsp --occ B.bsp --occluders dump.txt [--shard K/N]` does not trust the test. For every pair the occluder run removed, it samples points in both clusters, in thirds: inside their leaves (not in a solid brush), on their portals (a quarter unit inside), and a quarter unit in front of the parts of the faces drawn in their leaves that lie in the cluster. It traces every segment between the two sets against solid leaves and the dumped faces as the engine draws them (front only unless two-sided; displacements as their triangle grid, each triangle facing the way its winding does). One clear segment: the pair was wrongly removed, exit 2. A cluster where random draws find no point gets a fixed grid; if that finds none, the cluster is solid (a detail brush fills it and nothing drawn in it has air in front), and its pairs are counted apart. A pair left with no points is unchecked, exit 2. Pairs the occluder run gained are counted, not judged. Mutants that the suite and the checker both catch: the planar test reduced to "the centroid of C is in a face" (the slot fixture's pair is dropped; the checker finds 8 clear segments), and the heightfield test without its "under the surface at Q" step (the low ridge's pair is dropped; 1 clear pair).

## Measurements (2026-11-28, branch claude/issue-98 on 730664a1)

Every run: `-game <SDK Base 2013 Multiplayer>/hl2mp`, 32 threads on the shared 16C/32T box. "Exact" is the default flow, "merge" is `-mergeflow`. Pairs are unordered cluster pairs; leaf pairs are ordered visible leaf pairs (`vis_row` counts weighted by leaves per cluster); floor numbers are `game/bin/x64/scripts/pvs_cost.py` (what a player on the floor has in the PVS). Fightspace runs are merge only: the exact flow does not finish on them in useful time (`docs/visclusters.md`).

| Map | Flow | Clusters | Pairs removed (gained) | Leaf pairs before / after | Floor triangles before / after | Floor seen % before / after |
|---|---|---|---|---|---|---|
| validation_harder | exact | 330 | 0 | 107,080 / 107,080 | | |
| validation_vvis_visibility | exact | 900 | 0 | 810,000 / 810,000 | | |
| d1_trainstation_02_hrcs | exact | 1,011 | 101 (0) | 306,606 / 306,404 | 25,164.9 / 25,164.0 | 36.02 / 36.02 |
| d1_trainstation_02_hrcs | merge | 1,011 | 97 (0) | 307,026 / 306,832 | 25,218.5 / 25,217.6 | 36.10 / 36.10 |
| d1_trainstation_03 | exact | 1,010 | 77 (0) | 186,880 / 186,726 | 2,633.8 / 2,632.1 | 36.34 / 36.33 |
| d1_trainstation_03 | merge | 1,010 | 62 (0) | 187,420 / 187,296 | 2,650.2 / 2,648.8 | 36.44 / 36.44 |
| d2_coast_11 (567 displacements) | exact | 1,277 | 5 (0) | 823,836 / 823,826 | 5,629.3 / 5,629.2 | 60.69 / 60.69 |
| d2_coast_11 | merge | 1,277 | 5 (0) | 824,420 / 824,410 | 5,633.7 / 5,633.6 | 60.75 / 60.75 |
| fightspace3_unittest (208 visclusters) | merge | 411 | 2,591 (0) | 12,346,185 / 12,315,353 | 42,137.3 / 42,115.0 | 53.27 / 53.25 |
| fightspace3_novc (no visclusters) | merge | 3,981 | 5,230 (162) | 9,947,687 / 9,937,551 | 54,194.1 / 54,176.1 | 44.17 / 44.16 |

Where the drops came from (the flow's own counters, target windows tested and dropped): trainstation_02 exact 182,012,703 tested, 573,017 dropped by faces; trainstation_03 exact 5,575,612 / 4,977; coast exact 790,827,324 / 821,812; fightspace3_unittest merge 73,415,396 / 1,760,782 by faces and 37,899 by displacements; fightspace3_novc merge 326,796,136 / 502,644 by faces and 360,995 by displacements. The HL2 maps drop nothing by displacements: their displacement brushes leave the void under the terrain joined to the open space around it. On d2_coast_11 only 16 of 567 displacements are heightfields along their base normal at all; 544 move their vertices along mixed directions (sculpted terrain), median sideways move 78 units. Fightspace mounts 16 materials the SDK does not have (gm content); their faces are not occluders there.

The gain is small everywhere: at most 0.25% of the visible leaf pairs and 0.06% of the floor triangles. The pairs removed are mostly between small clusters next to detail walls, not the big open areas a player sees. fightspace3_novc's 162 gained pairs are the merge flow's: a window the occluders drop changes which windows get merged further on (at most `-mergestates` per portal), and a merge can come out wider; the exact flow never gained.

Vis time, seconds (flow line of the log). Runs of one map were consecutive (master, this build, this build with `-occluders`); the first validation_harder and trainstation_02 rows overlapped a suite run on the same box. The rows "again" were timed later, when the box was quieter, without and with `-occluders` alternating, twice:

| Map | Flow | Without | With -occluders |
|---|---|---|---|
| validation_harder | exact | 15.6 (master), 17.1 | 23.6 |
| d1_trainstation_02_hrcs | exact | 69.4 (master), 78.5 | 157.7 |
| d1_trainstation_02_hrcs again | exact | 55.6, 53.9 | 142.8, 174.3 |
| d1_trainstation_03 | exact | 15.3 (master), 17.0 | 28.0 |
| d1_trainstation_03 again | exact | 12.1, 12.0 | 14.0, 12.1 |
| d2_coast_11 | exact | 300.6 (master), 275.2 | 472.1 |
| d1_trainstation_02_hrcs | merge | 4.1 (master) | 7.4 |
| d1_trainstation_02_hrcs again | merge | 4.0, 3.5 | 6.7, 5.9 |
| d1_trainstation_03 | merge | 2.8 (master) | 2.2 |
| d1_trainstation_03 again | merge | 1.9, 1.3 | 1.7, 1.5 |
| d2_coast_11 | merge | 8.6 (master) | 11.4 |
| d2_coast_11 again | merge | 6.3, 5.9 | 9.1, 8.2 |
| fightspace3_unittest | merge | 33.8 (master), 35.1 | 465.1 |
| fightspace3_novc | merge | 107.5 (master), 108.5 | 954.2 |

The cost follows the number of target windows tested times the components a cluster lists: the exact flow tests at every recursion step (790 M tests on coast), and a big viscluster lists hundreds of components. On the HL2 maps a test that passes the side tests usually fails at the bounds check, after two cross-section hulls. A per (cluster, target portal) candidate list, or caching the cross-section per portal pair, would be the place to make it cheaper.

Soundness, `vvis_occluder_check.py` on every run above that removed pairs (24 samples per cluster): zero wrongly removed pairs and zero unchecked pairs on all of them. Pairs with a cluster that a detail brush fills (no air, nothing drawn with air in front; counted apart): trainstation_02 exact 1, trainstation_03 exact 3 and merge 3, fightspace3_unittest 29 (2,591 pairs, 974,720 segments), fightspace3_novc 52 (5,230 pairs, 1,879,096 segments; its 162 gained pairs are not judged).

Determinism: with `-occluders`, `-threads 1` wrote a byte-identical visibility lump to the 32-thread run on d1_trainstation_03 (exact and merge) and d1_trainstation_02_hrcs (merge), and the fixture suite checks the same on every fixture. Without `-occluders` the lump is byte-identical to master's on all seven maps with the merge flow, and on the five that are not fightspace with the exact flow (`vvis_pvs_compare.py`).

Recommendation: keep `-occluders` opt-in. On these maps it is sound but buys almost nothing, and costs up to 3x on the exact flow (trainstation_02) and up to 13x on the merge flow of an open map (fightspace). It helps where a detail wall or a terrain ridge closes a whole passage, which hand-built maps rarely leave to detail alone.
