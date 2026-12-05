# Adversarial review of design_exact-checker.md (#192, "sampled" to "proven")

Read-only. 2026-12-05, master 51d0de9b. Checked against `src/utils/vvis/occluders.cpp`, `flow.cpp`, `mergeflow.cpp`, the SDK 2013 client (`E:/GitHub/source-sdk-2013/src/game/client/viewrender.cpp`), and engine sources found locally (`E:/GitHub/SourceEngine2007/src_main/engine/*`; the same code is in `E:/GitHub/CSGO-Source-Code/cstrike15_src/engine`).

Scripts written for this review (all read-only, in this folder):
- `allowed_verts.py`: counts displacements whose `m_AllowedVerts` bits are cleared.
- `disp_allowed_cex.py`: a numeric counterexample to the heightfield proof.
- `behind_plane.py`: counts faces lying wholly behind their own plane.

## Verdict

The design is not sound as written. Three engine behaviours contradict its stated model:

1. displacements bordering a lower-power neighbour are drawn with vertices removed;
2. the 3D skybox view uses the sky_camera's row while its camera roams;
3. water reflections reuse the player's row along bent paths.

Each one gives a pair the design would call proven-hidden that is visible in game. Item 1 is also a live hole in today's `-occluders`, and in the checker, which shares the same model.

Several proof steps are also asserted without derivation:

- the drawn-ness lemma's "L only for c's leaf";
- V1's containment test when M or the leaf clip is used;
- V2's drawn-ness check against "final rows";
- E4's "culling by winding", which ignores the engine's per-face CPU plane cull.

What checks out:

- the cross-section construction (P4, P5);
- the leaf-polygon relaxation (P6: each line moved out by delta·|n_leaf·n| is a correct superset);
- the ChopWinding sliver loss (F4);
- "a view in solid draws everything" (`mod_vis.cpp` `Map_VisMark`, `outsideWorld`).

## H1 (high): the engine does not draw displacements as the full grid

**Design claims.** E5 says: "A displacement is drawn as its grid with CCoreDispInfo's alternating diagonals." Sections 4.4 and 5.3 re-prove H1-H9 on that model. Section 5.1 says V2 shares "the published displacement construction".

**What the engine does.**
- It loads `pDisp->m_ActiveVerts = pDisp->m_AllowedVerts` (`engine/disp_mapload.cpp:718`; cstrike15 `:740`).
- `TesselateDisplacementNode` (`public/disp_tesselate.h:52-90`) skips inactive vertices. A node's fan then joins the two active neighbours of an inactive edge vertex.
- VBSP clears those bits wherever a displacement borders a lower-power neighbour (`public/disp_common.cpp` `SetupAllowedVerts` / `DisableUnallowedVerts_R`).
- Neither `occluders.cpp` nor `vvis_occluder_check.py` reads `m_AllowedVerts` (grep: no hit).

**Measured** (`allowed_verts.py`):

| Map | Displacements with removed vertices | Removed vertices |
|---|---|---|
| d2_coast_11 | 17 of 567 | 62 |
| fightspace3_unittest | 12 of 319 | 128 |

All the removed vertices are edge vertices.

**Why the proof breaks.**
- The drawn triangle (centre, c1, c2) spans two grid cells. Over one cell, its height is a convex combination that includes c2, which is not a corner of that cell.
- So the per-cell bound "under the cell's lowest corner implies under the surface" (H8) is false there.
- The drawn outline is the chord c1-c2, not the model's polyline (H4).

**Counterexample** (`disp_allowed_cex.py`, prints `HOLE` cases):
- Setup: a power-2 member, 32-unit cells, a power-1 neighbour along y = 0, so (1,0) and (3,0) are inactive. Heights: row 0 is [100, 0, 0, 100, 100], row 1 is [0, 0, 0, 100, 100].
- Take S = (41.25, 22.01, 40.9) and T = (107.76, 16.7, 104.08).
- S lies over a cell whose highest corner is 0, and T over one whose highest corner is 100, so both are above every layer by more than 0.1.
- At fraction 0.84 the segment passes (97.1, 17.6, 94.0). That point is over cell (3,0), whose four corners are all 100, so the model calls it under by 6.
- The engine's chord triangle ((3,1), (2,0), (4,0)) is at 79 there.
- The segment meets none of the triangles the engine draws. The model drops the window; in game it is clear both ways.

**Fix (b).**
- Read `m_AllowedVerts`.
- Tessellate exactly as `TesselateDisplacement_R` does.
- Bound each drawn triangle (or each node) instead of each grid cell.
- Take the outline from the drawn boundary.
- Do the same in the checker. Its sampled "independent" check shares this model error today.

## H2 (high): the 3D skybox view breaks E1

**Design claims.** E1 lists "the 3D skybox camera" among views that "take the row of their own origin".

**What the engine does.** `CSkyboxView::Setup` (`viewrender.cpp:4888-4901`):
- renders from `sky3d.origin + player_origin / scale`;
- but calls `render->ViewSetupVis(false, 1, &m_pSky3dParams->origin.Get())`, which is the fixed sky_camera point.
- The server likewise adds the sky_camera origin's PVS for entity transmission.

**Counterexample.**
- A 3D skybox larger than 1024 units is split into several clusters, at least by VBSP's block grid.
- It contains func_detail buildings, which is the common way skyboxes are built.
- Pick a building that hides cluster K2 from every point of the sky_camera's cluster K0. With `-occluders` the pair (K0, K2) is removed.
- The virtual camera moves up to 16384/16 = 1024 units around the sky_camera and looks around the building. K2's world faces and props vanish from the sky.

Stock vvis keeps (K0, K2), because the flow ignores detail. So this is a regression that `-occluders` introduces, and no claim about P_A covers it.

**Fix.** Either:
- keep every pair whose row is read from the sky_camera's cluster, that is, exclude the sky_camera area from drops; or
- take P_A for that cluster to be the whole reachable skybox volume.

## H3 (high): water reflections reuse the player's row and draw bent paths

**Design status.** E1 marks the water reflection "unverified", and Theorem P still lists E1 among its assumptions.

**Verified.**
- `CAboveWaterView::CReflectionView::Setup` and `Draw` (`viewrender.cpp:5970-6010`) never call `SetupVis`.
- They build world lists with the main view's visibility, and draw world (and entities with `$reflectentities`) from the mirrored camera.

**Counterexample.**
- Room C is a quadrant x > 0, y > 0 with a reflective water floor.
- Room A opens onto the x = 0 wall at y in [y1, y2]; room B opens onto the y = 0 wall at x in [x1, x2].
- A func_detail box partition runs along x = y from the corner, longer than the largest x·y/(x+y) of the door spans. Every straight A-B line crosses the diagonal inside it, so `-occluders` removes (A, B).
- A reflected path from A goes to a water point on the diagonal past the partition's tip, then into B.
- The reflection seen from A should show B's interior through B's door. B is not in A's row, so it shows the void instead. Stock keeps (A, B).

No straight-segment certificate, V2 included, can cover reflected paths.

**Fix.** For a cluster that sees a reflective water surface, either keep every pair reachable by mirroring, or keep drops away from such clusters.

## H4 (medium-high): the drawn-ness lemma needs L everywhere, and the "c's leaf only" claim is unfounded

**What section 6.1 does.** It argues about the first front crossing x from p, which lies in some leaf of some cluster Y.

**Where it fails.**
- Y in A's row only helps if x's face is listed in Y. That is L at Y, an arbitrary leaf.
- V1's rule only ties certificate faces to the drop's cluster c. The first front crossing on a given segment need not be the certificate crossing of the window that killed that segment's chain.
- Without the leaf clip (a multi-leaf cluster), even the certificate's crossing is in no known leaf of c.
- c being in A's row is never shown.

So "with V1's rule ... L is only needed for c's own leaf" does not follow. L's 0.001 gap (`vbsp/detail.cpp:113`) stays open for the V1-only corollary. The suggestion that default-on with V1 alone is "certified" inherits this gap. V2's direct row check avoids it, but see H7.

## H5 (medium): the engine culls faces by plane on the CPU before winding

**Design claims.** E4 says faces are culled "by winding".

**What the engine does.**
- Leaf (func_detail) faces are skipped when `dot(n, eye) - dist < BACKFACE_EPSILON`, which is -0.01 (`gl_rsurf.cpp:57`, `:2494-2499`).
- Node faces are drawn only on the node side of the eye, with no epsilon and no `$nocull` exception (`:2706`).

**The latent hole.**
- vvis centres the slab on the vertices' range and asks S only to clear `dhi + 0.05`.
- For a face whose vertices all lie more than 0.06 behind its planenum plane, a camera between the slab and the plane sees the triangles' winding front, but the face is never drawn. That is a hole.
- Today's cap only bounds |dist| ≤ 0.5. On the four maps measured, no usable face lies wholly behind by more than 0.011 (`behind_plane.py`), so nothing is exposed yet.
- V1 explicitly drops the flatness cap ("no flatness cap is needed for soundness"), which makes this reachable on other compilers' BSPs.

**Related.** A `$nocull` node face is not drawn from behind. Its back instance is certified as a drawn front crossing that the engine never draws; solid masks this in practice.

**Fix (b).** Require every vertex of S and M at least 0.01 in front of the planenum plane, in interval arithmetic (for node faces, strictly in front). Treat `$nocull` as two-sided only for leaf faces.

## H6 (medium): V1 step 5 does not specify the containment test with M or the leaf clip

**What step 5 gives.** It proves proj(K) ⊆ H by testing that "every vertex-pair crossing point lies strictly inside H (or the clip polygon does)". That works only for K = conv(A∪B) ∩ slab.

**Where it fails.**
- With M, K = K1 ∩ K2. H is C grown by 0.05, and C = proj K1 ∩ proj K2 is smaller than either hull, so K1's crossing points are generally outside H.
- With the leaf clip, the leaf polygon's vertices are far outside H. The flush-wall case is exactly the one where C's boundary is the leaf's.
- Containment of an intersection needs its vertices, which are constructed points, or a 2D LP per edge of H (is K1 ∩ K2 ∩ L on the outer side of the edge empty?).

These are not "orientation predicates on doubles". This is fixable (exact rational LP), but as written the certificate cannot be checked in the very cases that produce most drops.

## H7 (medium): V2's drawn-ness check is circular

"Every face used as a forward witness has a listing leaf whose cluster is in A's final row." The final rows depend on which pairs V2 itself removes. A witness in Y for (A, B) can be invalidated when (A, Y) is also proven and removed in the same pass.

**What it needs.**
- A monotone fixpoint: remove all proven pairs, re-check every witness against the resulting rows, restore the failures, and repeat. Restoring only adds to rows, so this converges.
- "Witness" must mean every face of Σ, since the winding argument does not say which triangle is crossed.

Neither is specified.

## H8 (low): closed areaportals

E2 says "areaportal culling only removes more" (the cited argument "A6, section 6" does not exist in section 6). That holds for open portals only.

- Areas need not be convex. A segment from A to B, both in area 1, can pass through area 2, where the witness lies.
- With that areaportal closed, area culling drops the witness while B, in the camera's own area, is still drawn.
- Stock shows B through the gap; `-occluders` shows void.

It relies on a door entity covering every closed areaportal. That is a mapping convention, not a stated assumption.

## H9 (low): the reduction in 5.2 is not exhaustive

"Every segment either passes through the interior of a solid leaf or exits A through a portal" is false for segments through an edge or vertex where solid leaves meet with air on the other quadrants (a checkerboard corner). Such a segment crosses no portal and no solid interior, so neither (i) nor (ii) holds, and the pair claim as worded is false there.

It is measure-zero and the same in stock, but a claim labelled "proven" must say "for an open dense set of lines", or take (i) on the closure of solid.

## H10 (low / nit): the interval error model

Section 6.2 I says "degree-3 determinants up to about 4e13, error 1e-2, margins of 1e3 or more". In fact:
- With raw coordinates up to ±16384, |det| reaches about 2e14 and the error about 0.1.
- The margins scale with window and edge sizes: a 1-unit sliver portal at 0.05 clearance gives a determinant of about 0.05.

Soundness still rests on the exact fallback. But "intervals decide all of them, a refusal means a real near-degeneracy" (4.4) and the cost estimate (4.6) are unfounded. Translate to local coordinates before evaluating.
