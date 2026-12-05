# #192: the route to a proven-sound, default-on `vvis_optix -occluders`

Synthesis of `design_proof.md`, `design_exact-checker.md`, `design_restructure.md` and their three refutations (same folder), checked against master 51d0de9b: `src/utils/vvis/occluders.cpp`, `flow.cpp`, `mergeflow.cpp`, `vvis.cpp`, `src/utils/vbsp/disp_vbsp.cpp`, `.agents/scripts/vvis_occluder_check.py`, `docs/vvis_occluders.md`, `docs/vvis_mergeflow.md`. Nothing was built or run for this synthesis. The measurements quoted are the reviewers' scratch scripts in this folder.

## 0. Verdict

**The present test cannot be made the proof.** What `Occluders_Block` proves is a statement about the lines *inside the flow's windows*, and those windows are not supersets of the real sight lines:
- `ChopWinding` loses a sliver up to `ON_VIS_EPSILON` (0.01) thick.
- `ClipToSeperators` accepts pass points 0.01 on the wrong side, and the lever arm amplifies the loss. The exact-rational counterexample in `refute_sep_amplification.py` puts a real line 0.484 outside the clipped T, from a 0.004 offset.
- VBSP's 0.1 portal chop drops slivers from the `.prt` windings, and `WindingIsTiny` deletes thin openings outright.
- `.prt` planes sit up to 4.1e-3 off their walls.

No fix inside `occluders.cpp` repairs that. Repairing the flow (conservative chops, verified separators, portals rebuilt from the BSP) is a project of its own: it changes every map's default lump, and it still leaves chain completeness for visclusters open. On top of this, the reviews found that the straight-segment model, which every design assumed, is wrong in ways that make geometry vanish in game today, with the flag opt-in:
- the 3D skybox draws from a roaming eye using the sky_camera's row;
- water reflections reuse the player's row along bent paths;
- static props are listed by their collision hull and detail props by their origin;
- the engine culls whole faces against their own plane on the CPU;
- `m_AllowedVerts` displacements are drawn with vertices removed;
- `$ignorez`, `$flags`, `MaterialModify` and nested `$nocull` slip through both material tables.

**The default-on route is an exact pair prover, run inside vvis as a post-pass, that restores every pair it cannot prove.** It works from the BSP alone, independent of the flow, the `.prt` file and the fast test.
- Today's fast test stays as the *candidate generator*. Its soundness stops mattering for correctness: it decides only which pairs the prover is asked about.
- The prover checks drawn-ness against the final rows, on the engine's real triangles, under an engine model audited by reverse engineering (REA) on the shipped binaries and a material model whitelisted and audited against the shader source.
- Engine views that break the straight-segment model (skybox, reflections, props) are handled by explicit restore rules.
- An unproven pair costs tightness, never correctness, so results never trade quality for compile time.

Default-on is honest only when that post-pass exists. Before it, the flag must stay opt-in. The cheap model fixes (step 2) should land regardless, because they close live holes in the opt-in flag.

## 1. The statement to be proven

### 1.1 Definitions

- **R0**: the rows of the same flow (default or `-mergeflow`) run without occluders, after `CompressAndCrosscheckClusterVis` (`vvis.cpp:293`).
- **R**: the rows `-occluders` writes.
- **Cam(X)**: the closure of cluster X's non-solid leaves. Detail brushes do not split the tree (header `occluders.cpp:6-8`; the checker's `in_solid_brush` exists because detail brushes sit inside non-solid leaves), so this includes the inside of detail brushes. `refute_proof` R10 says otherwise and is wrong on this point.
- **Target(X)**: Cam(X) together with:
  - the render hull of every static prop whose leaf list contains a leaf of X;
  - the render extent of every detail model or sprite binned to a leaf of X.

  Brush entities and client renderables are linked by their bounds, so they need nothing extra.
- **Drawn from a.** A triangle t of face f is drawn from camera a when all of the following hold:
  - t is one of the triangles the engine draws for f: the fan, or the `PRIM_TRILIST` primitive with `vertCount == 0`; for a displacement, `TesselateDisplacement` with `m_AllowedVerts`;
  - f's material is opaque under the audited model M;
  - a is in front of f's own dplane by more than the engine's back-face epsilon;
  - f is listed in some leaf ℓ (for a displacement, linked to ℓ) such that cluster(ℓ) ∈ R[cluster(a)], and the crossing point lies inside the stored short bounding box of ℓ and of each of ℓ's ancestor nodes. This last condition is what survives frustum culling.
- **Hidden from a.** A segment from camera a to point q is hidden from a when either:
  - it passes through the interior of a structural solid leaf (assumption S, stock's own); or
  - it meets, at a point x with |x - a| ≥ R_near(cluster(a)), a triangle drawn from a, from the side facing a.

### 1.2 Theorem (soundness of `-occluders`, relative to the default flow)

For every unordered pair (A, B) with B ∈ R0[A] and B ∉ R[A]:
- (i) every segment from a ∈ Cam(A) to q ∈ Target(B) is hidden from a;
- (ii) every segment from b ∈ Cam(B) to q ∈ Target(A) is hidden from b.

Both hold for all segments outside the closed measure-zero set of segments lying in a boundary plane of a solid leaf (the stability convention). In addition:
- R is symmetric;
- R ⊇ R0 minus the proven pairs;
- no pair is removed whose either cluster lies in a 3D-skybox area;
- no pair (A, B) is removed if some cluster W listing a reflective surface has W ∈ R0[A] and B ∈ R0[W].

This is relative to R0: `-occluders` never removes a pair that is visible under the model. It does not claim the default flow is complete. The default flow's own 0.01-scale losses are inherited from stock and are a separate question.

### 1.3 The model the theorem is stated under

| Id | Assumption | How it is established |
|---|---|---|
| M | The audited whitelist calls opaque only materials the engine draws opaque in every runtime state, and the runtime resolves the same VMT the compile read (same game content, map pak). | Not provable. Key and proxy whitelist (step 2a), audited against the SDK 2013 shader source. An independent second table in the checker, and the `rules` mutation suite. |
| E1 | World faces in a visible, frustum-passing leaf are drawn: fan, or primitive index list. Frustum culling uses the stored short boxes of leaves and nodes. | REA plus the local engine source (step 1). |
| E2 | CPU face cull: a leaf (detail) face is skipped when `dot(n, eye) - dist < BACKFACE_EPSILON` (-0.01). A node face is drawn only from its node's front side, `$nocull` or not. | `gl_rsurf.cpp:57, :2494-2499, :2706` in `E:/GitHub/SourceEngine2007` per `refute_exact-checker` H5; confirmed by REA on the shipped `engine.dll` (step 1). |
| E3 | Displacements are linked to every leaf their box touches. Their vertices are `public/builddisp.cpp`'s formula in float32; any evaluation order lies within a rigorous per-vertex bound below `EPS_LATERAL` (E3'). Sewn edges are bit-identical only if REA shows `GenerateDispSurf` compiled as scalar SSE in source order (E3''). | E3' by a written float error bound (no REA needed). E3'' and the linking by REA (step 1). Without E3'', no sewing in the prover. |
| E4 | Near plane `VIEW_NEARZ` 7. Player FOV is capped as in SDK 2013, so R_near = 16 covers 4:3 through 21:9 (11.2 / 12.8 / 15.3). | REA on `client.dll` (step 1). Camera entities with a wider FOV raise R_near for the cluster they start in. |
| E5 | Only these views read a row other than their own eye's: the 3D skybox (the sky_camera row) and water / reflective-glass reflections (the main row). `point_camera` uses its own origin. | `viewrender.cpp:4888-4901` and `:5970-6010` in `E:/GitHub/source-sdk-2013`, verified by `refute_exact-checker`; shadow-depth views to be checked in step 1. |
| E6 | The rasterizer is watertight on bit-identical shared edges of faces with the same vertex shader, and covers a pixel ray that meets a triangle at least μ inside its other edges (μ ≤ `EPS_COVER` up to about 24,000 units at 1920 px and 90°). | GPU rule (D3D rasterization rules). The prover glues only faces with the same shader (step 2b). |
| S | Structural solid leaves are opaque. | Stock vvis's assumption. Not new. |

### 1.4 Outside the theorem, stated

These are the owner decisions in section 8:
- non-render consumers of the PVS: entity transmission and its side effects (dynamic lights, render-to-texture shadows, NPC wake-up), and the PAS;
- dynamic entities whose geometry leaves their surrounding box;
- closed areaportals with no covering door (a map bug that already shows void in stock);
- raster cracks at junctions that are not shared edges;
- runtime content that differs from the compile's.

## 2. Per-decision table

Status, judged against the claim each decision rests on:
- (a) provable as written;
- (b) provable after the named change;
- (c) not provable in its present form.

The last column says what the route does with it. Under the route, the fast path's (c) items do not have to be fixed for soundness: the prover is the trust path. They are fixed where that is cheap and keeps the candidates close to what the prover will accept.

### 2.1 Where a drop takes effect

| # | Decision (file:line) | Claim it rests on | Status | Route |
|---|---|---|---|---|
| D0 | `flow.cpp:868-874`, `mergeflow.cpp:872, 898`: T is neither marked nor flowed through. | The windows S, W, T contain every crossing of every sight line through the chain. | (c). `ChopWinding` ON-then-BACK edges get no split point (`flow.cpp:167-179`), losing a sliver up to 0.01. Separators are accepted with pass points down to -0.01 (`:313`), and the loss grows with \|source→target\| / \|source→pass\| (0.484 at T from 0.004, `refute_sep_amplification.py`). `CONTAIN_EPS` 1e-6 is slack on the unsafe side (`mergeflow.cpp:63, 392`). `BasePortalVis` uses the 0.01 band (`flow.cpp:1369, 1381`). The `.prt` loses 0.1 slivers and tiny portals (`vbsp/portals.cpp:423, 431, 488-500`), and its planes sit up to 4.1e-3 off their walls (`prt_plane_off.py`). | Not fixed. The prover never reads windows, so D0 only generates candidates. |
| D1 | `vvis.cpp:293`: the cross-check | Each row ⊇ {B : some segment not hidden}. | (a) | Kept. The prover proves both directions. |
| D2 | `flow.cpp:778-784`: the narrowed `portalvis` feeds other bases' mightsee | A line blocked on a sub-piece is blocked. | (a) | Kept. |

### 2.2 Planar path (`Occluders_Block` :2536-2587 → `CoverOneWay` :1453 → `CoverCommon` :1375)

| # | Decision | Exact claim | Arithmetic and margin | Status | Change (fast path) / prover |
|---|---|---|---|---|---|
| P1 | Face geometry eligibility, `:2071-2090` | Every drawn triangle turns clockwise from the front (no fold), and the face lies within `EPS_SLAB_MAX` 0.5 of its plane. | The fan sign `t = n·((pk-p0)×(pk+1-p0))` is in double and not exact. It checks the fan, not the primitive the engine draws: 47 faces on d1_02 and coast have counter-clockwise primitive triangles and pass the fan check (`prim_check2.py`). | (c) as a premise. (b) by the intersection-number lemma on the drawn triangles. | Read primitives (reject strips and `vertCount > 0`). Build ∂Σ by exact cancellation of triangle edges. Drop zero-area triangles before cancelling. Use an exact orient3d filter. |
| P2 | Material, `s_MatRules` `:492-526`, `ScanKeys` `:634-700` | The engine draws the face opaque, from the front (both sides with `$nocull`), in every state. | Not arithmetic. | (c) | Whitelist and audit (step 2a). Misses today, in both vvis and the checker: `$ignorez`, `$wireframe`, `$flags`/`$flags2`, `MaterialModify(Animated)`, proxies writing `$no_draw` or other vars, fallback blocks naming another shader, `$fallbackmaterial`, and `$nocull` taken from any nested block, which is anti-conservative (`:644-646, :672-673`; checker `:252-270`). |
| P3 | Leaf-list filter, `:2030-2040` | Listed faces are drawn. | exact | (a) given E1 | The prover checks drawn-ness itself (section 3.3). |
| P4 | Component gluing, `BuildPlaneComponents` `:937-1042` | Interior edges cancel exactly, so the drawn surface has no crack there. | Exact `==` on float positions. | (a) for shared vertices. Watertightness across different shaders is unverified (`refute_restructure` #15). | Glue only faces with the same shader (step 2b). |
| P5 | Slab, `SlabDelta` `:776`, `:1017-1040` | Every vertex lies strictly inside \|dist\| < delta'. | Pad 1e-6, except **no pad when delta == 0**. | (b) | Always pad. |
| P6 | Side tests, `AllBeyond` `:1391-1395` | S and W are in front of the slab by 0.05, T behind. Then the camera sees the face's front. | 0.05 against about 1e-11. | (c) against E2: a one-sided face lying wholly 0.06-0.5 behind its dplane is culled by the engine, yet vvis counts it. The worst measured is 0.0396 (fightspace3, `plane_side.py`): latent, permitted. (c) against E4 for cameras within R_near. | Also require S and W (forward) and T (reverse) to be in front of the component's dplane by `EPS_SIDE`. Two-sided only for leaf faces. R_near enters only in the prover. |
| P7 | Cross-sections, `CrossSection` `:1343-1365`, `Hull2` `:260-308` | The computed hull contains proj(conv(X ∪ Y) ∩ slab). | Points rounded both ways (bound 1.6e-4, observed 1.3e-6, `xs_err.py`). `Hull2`'s `<= 0` can pop a true vertex. | (b) | The prover uses certified containment of vertex-pair crossings in a hint polygon. The fast path is unchanged. |
| P8 | Clip to cross(M, B), `:1411-1419` (`ClipConvex`) | The passage lies in both sets, so it lies in their intersection. | Intersecting two sets rounded both ways loses a spike of eps/sin(θ/2) at sharp corners. | (c) for grazing corners. (b) with grown operands. | Not used by the prover (plain shafts only, so `refute_exact-checker` H6 does not arise). |
| P9 | Leaf clip, `:1427-1432`, region `:2188-2228` | The passage between W and T lies in the convex leaf L. | Lines moved out by delta'·\|cos\| (a correct superset for lines in L). | (c) at the window level: `.prt` windows stick out of L by up to 0.196 (fightspace3_novc) and real lines are not inside the windows (D0). `design_proof`'s C5 eps_R 1e-7 is below even the axial stick-out of 1.25e-7 and 4.1e-7. | Not used by the prover. |
| P10 | Wall skip, `:2229-2253` (`<= 0.0`, no tolerance) | A skipped edge lies on or outside L, and C ⊂ L, so C cannot cross it. | Rounded projected lines, about 1e-12. | (c): it rests on P9's premise. The exact predicate alone does not save it, and `design_restructure`'s 3D variant (C2) is false in projection on tilted walls (`refute_restructure` #7). | The prover replaces it with prism-solid fusion (section 3.2), proven in 3D. Tilted walls are refused. |
| P11 | Bounds pre-check, `:1467-1470` | Filter only. | | (a) | Kept. |
| P12 | Outline distance, `SegHitsGrown` `:1476-1489` | Distance(π(counted ∂Σ), C) > `EPS_COVER`. | Pushed-out half-planes ⊇ 0.1-neighbourhood. | (a) | The prover uses the same test, with ∂Σ from drawn triangles. |
| P13 | Centroid in a face, `PointInConvex` `:1492-1503` | Degree ≥ 1 on C's component. | Slack 1e-7 < 0.1. Tests the kernel of a non-convex face (conservative). | (a) | The prover uses an exact winding number of π(∂Σ). |
| P14 | Both directions, `:2562-2586` | One forward and one reverse component. | | (a) | Same structure per cell. |
| P15 | Shape cache, `:1459-1462` | The key determines everything `CoverCommon` reads. | exact | (a) | Kept. |
| P16 | Drawn-ness (implicit): a component is listed for a cluster when one of its faces is (`:2138-2151`) | The face actually crossed is drawn from both ends. | | (c) unstated. It needs VBSP to list each face in every leaf it reaches, everywhere (`refute_exact-checker` H4, `refute_restructure` #8, `vbsp/detail.cpp:113` epsilon 0.001), plus boxes that contain it (`refute_proof` R9). | Checked directly by the prover against the final rows and the stored boxes, as a monotone fixpoint (section 3.3). |

### 2.3 Heightfield path (`:2605-2623` → `HeightfieldBlocks` :1633)

| # | Decision | Exact claim | Status | Change / prover |
|---|---|---|---|---|
| H0 | Member eligibility, `BuildDispMember` `:1088-1228` | The engine draws the full grid, two triangles per cell, at these float32 positions within `EPS_LATERAL`. | (c) as worded: the engine skips `m_AllowedVerts`-inactive vertices (17 of 567 displacements on coast, 12 of 319 on fightspace3, `allowed_verts.py`), and neither vvis nor the checker reads them. This repo's VBSP snaps every inactive vertex onto the tessellated surface (`vbsp/disp_vbsp.cpp:442-512`), so the per-cell bound still holds up to snap rounding on its own BSPs. It does not hold for a BSP that was not snapped (`disp_allowed_cex.py`). | Fast path: read `m_AllowedVerts`, require every inactive vertex to lie within `EPS_LATERAL`/2 of the engine triangle over it, else leave the member out. Prover: the engine's own triangles. E3' by a rigorous float bound. |
| H1 | Sewing, `:2362-2400` | The engine's vertices on a sewn edge are bit-identical on both sides. | (c) without E3'' | The prover sews only if step 1 confirms E3''. Assert multiplicity 1. |
| H2 | Projection P, `:1640-1656` | Exact identity. | (b): grow by its rounding bound. | Prover |
| H3, H4 | Outline and centre over a cell, `:1658-1701` | | (a) under E3' | Prover: outline from the drawn boundary. |
| H5, H6 | S and T above, `SideOfSurface` `:1575-1626` | Grown cells, grown skip boxes. | (a) under E3' | Prover: per drawn triangle. |
| H7 | Q planes, `:1719-1813` | | (a) under E3', relative to the windows (D0) | Prover on cells. |
| H8 | W in place of S, `:2612` | | (a) | n/a |
| H9 | Group listing by bounds ±1, `:2454-2461` | A superset of the engine's linking. | (a) given E3 | The prover checks linking against the boxes. |
| H10 | Displacement cull | The engine does not cull displacements by their base plane (or does). | Unknown | Step 1. If they are culled, add the base-plane side test. |

## 3. The route

### 3.1 Architecture

1. With `-occluders` (later: by default), vvis runs the flow without occluders and keeps R0. Then it runs the flow with occluders (today's code: the candidate generator) and gets R'.
2. The candidates are the pairs in R0 \ R'. For each candidate, the **pair prover** (new, `occluder_prove.cpp`, sharing no geometry code with `occluders.cpp`) attempts the theorem's (i) and (ii), with a deterministic per-pair cell budget.
3. Rule restores, before proving:
   - pairs touching a 3D-skybox area are never candidates (the exclusion also lives in `Occluders_Init`, step 2d);
   - candidates covered by the reflection rule (§1.2) are restored.
4. **Fixpoint.** Remove every pair proven geometrically, then re-check each removed pair's drawn-ness obligations against the resulting rows. Restore the failures and repeat. Restoring only adds bits, so obligations that held keep holding, and the loop ends.
5. `-occluderdump` also writes, per removed pair, the witness faces and displacements. Any later face-removal pass (#102) must keep them.

The prover is per pair and independent of thread scheduling, and its budget is counted in cells, so the lump is the same at any thread count and does not depend on RAM.

### 3.2 The pair prover

**Domain.** The leaf polytopes of A and B come from their tree-path half-spaces, grown outward by 1e-3. That gives supersets of Cam, so blockers in the band are ignored (conservative). Exit facets are the facets of A's polytopes, except those shared by two A leaves and those whose outward prism of depth 1e-3 is proven solid. Entry facets of B are defined the same way. Each object hull in Target adds its own facets.

Every segment from Cam(A) to Target(B) either passes through solid or has a last exit point s and a first entry point t after it. The piece s..t avoids the interiors of A and B, so blockers inside A or B are never used. No `.prt` file and no flow window is read, which closes D0, P9, P10, `refute_proof` R2/R3 and `refute_restructure` #1/#11 at once.

**Cells.** A cell is (σ, τ): convex sub-polygons of an exit facet and an entry facet. A cell is closed when it has a forward certificate (camera at the σ end) and a reverse certificate (camera at the τ end; only for Cam-to-Cam facet pairs). The two may come from different blockers. An unclosed cell is split, the larger polygon into four. The cell budget is per pair; on exhaustion the pair is restored. A cell whose centre segment is exactly clear means the pair is visible: restore it at once and report it.

**Certificates.**
- *Solid.* A plane separating σ from τ whose slice of conv(σ ∪ τ) descends the BSP entirely into structural solid leaves, by conservative classification with splitting. Valid both ways (S).
- *Planar*, one direction, for a component O with dplane (n, d):
  - Σ is the drawn triangles of O's faces; ∂Σ is the triangle edges that do not cancel exactly (step 2b's gluing rule); [lo, hi] is the outward-rounded range of n·v over Σ.
  - Every vertex of σ satisfies n·x > hi + `EPS_SIDE` and n·x - d > 0.01 + `EPS_SIDE` (E2; for a node face, strictly in front). Every vertex of τ satisfies n·x < lo - `EPS_SIDE`.
  - A hint polygon H is certified to contain the projections of all vertex-pair crossings at lo and hi. Those are exactly proj(conv(σ ∪ τ) ∩ slab).
  - **Prism-solid fusion.** A ∂Σ edge e is *skipped* only if the prism {p : π(p) ∈ H ∩ far half-plane of line(e), lo ≤ n·p ≤ hi} is proven solid. Let N = H ∩ ⋂ near half-planes of the skipped edges. N is convex.
  - No counted edge comes within `EPS_COVER` of H.
  - The exact winding number of π(∂Σ) around one point of N's interior is ≥ 1.
  - *R_near*: the slab region over N is at least R_near(A) from every leaf polytope of A.

  *Why it holds.* Take a line of the cell. If its projected passage leaves N, part of that passage lies over a far half-plane inside H, within the slab, hence in a solid prism: the line is hidden (S). Otherwise its passage lies in N, which no counted edge meets and whose boundary carries only skipped edges. The passage then crosses Σ with algebraic intersection number equal to the winding number. This is the intersection-number lemma of `design_proof` §3 and `design_exact-checker` §4.3, which no review broke. It needs no fold-free, flatness or convexity premise. So the line meets some triangle of Σ from its front at depth ≥ R_near. A wall square to P (`hall_detail_flush`) gives a solid prism and still closes. A tilted wall leaves an air wedge, which is refused, and correctly so.
- *Heightfield*: `design_exact-checker` §4.4 on the engine's triangles (`TesselateDisplacement` with `m_AllowedVerts`), with the margins of H3-H7 under E3', σ and τ in place of S and T, and the same R_near and drawn-ness obligations. Sewing only under E3''.

**Arithmetic.** Inputs are float32 BSP data, exact in double. Evaluation is interval arithmetic in cell-local coordinates (outward rounding by `nextafter` after each operation), with Shewchuk adaptive orient2d/orient3d as the exact fallback whenever an interval contains 0. A refusal is "cannot decide", which means restore. No floating-point LP is on the trust path.

### 3.3 Drawn-ness, checked rather than assumed

A certificate says the line meets *some* triangle of Σ from the front, not which one. So the obligation covers every face of Σ whose projection meets N (and every displacement over P). The part of that face over N must be covered by the stored short boxes, and their ancestor node boxes, of the leaves that list it (for displacements: the leaves its box links it to, E3) and whose cluster is in R[A] (forward) or R[B] (reverse).

Then the crossing x, which lies on a segment to a point in view, is in the frustum and inside the box of a visible listing leaf: the face is drawn (E1). This closes the VBSP listing epsilon (`detail.cpp:113`), the truncated short boxes (`writebsp.cpp:146-147`) and the circularity found in `refute_exact-checker` H7. The induction that `refute_proof` R7 found ill-founded is not needed.

## 4. Implementation plan

Each step lands on its own. "Four maps" means d1_trainstation_02_hrcs (exact and merge), d1_trainstation_03 (exact and merge), d2_coast_11 (merge) and fightspace3_unittest (merge, checker sharded 8 ways), all with `-game <SDK Base 2013 MP>/hl2mp`, as in `docs/vvis_occluders.md`. Every step updates that doc and the header comment.

**Step 1: engine-facts audit.** Docs only. Size: small to medium, about a day.
- Method: REA on the shipped SDK 2013 MP x64 `engine.dll` and `client.dll`, plus the local engine and SDK sources.
- Facts to record, each with function address and binary hash:
  - E2: `BACKFACE_EPSILON`, the node-face rule, `$nocull` handling;
  - displacement drawing (allowed-verts tessellation, culling, leaf linking);
  - `GenerateDispSurf`'s compiled float operations (E3'');
  - `VIEW_NEARZ` and the FOV cap (E4);
  - which views call `ViewSetupVis` with which origin (skybox, reflection, refraction, shadow depth, monitors);
  - static and detail prop leaf use;
  - primitives drawn by index list;
  - leaf and node box frustum culling.
- Files: `docs/vvis_occluders.md` (new "Engine model" section).
- Acceptance: every row of §1.3 marked confirmed or refuted, with its evidence. A refuted row changes the rule it feeds before step 4 lands.

**Step 2a: material whitelist, in vvis and the checker together.** Size: medium, about 300 lines plus fixtures.
- Rules:
  - every key must be on an audited whitelist, else the face is not an occluder;
  - any `$flags`, `$flags2` (and `_defined`), `$ignorez`, `$wireframe` or `$fallbackmaterial` disqualifies;
  - a block named after a shader outside the table disqualifies;
  - `Proxies` are allowed only from an audited list whose `resultVar` is a texture transform or frame variable;
  - `$nocull` counts only in the root block, and only when no nested block names it.
- Files: `occluders.cpp` (`s_MatRules`, `ScanKeys`); `vvis_occluder_check.py` (its own table, new `--disable-rule` entries); `tests/vvis_sightline/occluder_fixtures.py`.
- New fixtures, all expected kept and written first (each fails on the build before, because the checker shares the blind spot): `hall_detail_ignorez`, `_wireframe`, `_flags_translucent` (`$flags 2097152`), `_materialmodify`, `_proxy_nodraw`, `hall_card_nocull_fallback`.
- Acceptance:
  - `bash .agents/scripts/run_suites.sh --only vvis_sightline,vvis_mergeflow` passes, including the `rules` case with one variant per new rule;
  - `vvis_occluder_check.py` on the four maps prints 0 wrongly removed and 0 disagreements;
  - record occluder faces and pairs removed per map, before and after (the loss is the cost of M).

**Step 2b: face model.** Size: medium, about 250 lines.
- Changes:
  - the dplane side rule (P6);
  - two-sided only for leaf faces;
  - drawn triangles from primitives, with the triangle-edge outline and an exact orient filter (P1);
  - slab always padded (P5);
  - gluing only between faces with the same shader (P4).
- Files: `occluders.cpp` (`Occluders_Init` `:2043-2108`, `BuildPlaneComponents`, `CoverCommon`'s side test); the checker (primitives, the plane-side cull, the node-face `$nocull` rule).
- Fixture: `hall_card_behind_plane` (post-compile: a one-sided card's vertices moved 0.25 behind its dplane, with a window between the slab and the dplane). Expected kept; written first.
- Acceptance:
  - the suites pass;
  - on the four maps, windows dropped and pairs removed are no higher than before, with the difference listed;
  - checker 0.

**Step 2c: displacements.** Size: small to medium, about 150 lines.
- Changes: read `m_AllowedVerts`, and check the snap invariant per member (H0). The checker tessellates exactly as `TesselateDisplacement` does, written apart in numpy.
- Files: `occluders.cpp` (`BuildDispMember`); the checker.
- Fixture: `valley_disp_unsnapped` (post-compile: an inactive edge vertex lifted, the `disp_allowed_cex.py` shape). Expected kept; written first.
- Acceptance:
  - the suites pass;
  - coast and fightspace3: displacements used and windows dropped by displacements are unchanged (VBSP snaps);
  - checker 0.

**Step 2d: 3D skybox exclusion.** Size: small, about 60 lines.
- Change: `Occluders_Init` floods the clusters reachable through portals from each `sky_camera`'s cluster and lists no occluders for them. The 3D skybox room is sealed, so no chain from the main map enters it.
- Files: `occluders.cpp`; the checker reports a removed pair inside that area as an error.
- Fixture: `skybox_detail_building` (a skybox room whose detail building hides one cluster from the sky_camera cluster). Expected kept.
- Acceptance: the suites pass; pairs removed on the four maps are printed (coast has a 3D skybox).

**Step 3: pair prover prototype in Python.** Size: large, about 1,500 lines.
- What it is: `.agents/scripts/vvis_occluder_prove.py`, reusing the checker's `Bsp` reader and material table but not vvis's code. It implements §3.2-3.3, including Target extents (static prop render boxes from the VVD vertices, detail objects from the detail lump), R_near as a parameter, and the fixpoint against the BSP's rows.
- Exit codes: 0 all proven; 2 a clear segment (printed); 3 not proven within budget.
- Acceptance:
  - every removed fixture pair is proven;
  - the documented mutants, rebuilt as in the doc's mutant table, are caught: one-way planar on `hall_card_oneside` and centroid-only coverage on `hall_detail_gap` give exit 2. Sewing within 0.05 on `valley_disp_step` must give exit 2 with the 0.02-slit segment; the sampled checker misses it today, and catching it is the measurable gain over sampling;
  - on d1_trainstation_03 exact (32 pairs) and merge (19): proven / clear / not-proven counts, cells per pair and CPU time, each at R_near 0 and 16;
  - count the static and detail props whose render extent leaves their listed clusters.
- Gate: those numbers decide the C++ cell budget and the R_near decision (section 8).

**Step 4: C++ post-pass.** Size: large, about 2,000 lines.
- What it is: `occluder_prove.cpp` (new) plus `vvis.cpp` (run the flow without occluders first under `-occluders`, keep R0, candidates, prover, reflection rule, fixpoint). CalcPAS then follows decision 2.
- Also:
  - the dump writes witnesses;
  - the report line says proven / restored / budget-exhausted;
  - sewing is accepted only if step 1 confirmed E3'';
  - `OCC_VERIFY` is removed.
- Acceptance:
  - `run_suites.sh --only vvis_sightline,vvis_mergeflow` passes: removed fixtures are still removed, and the lump is byte-identical at `-threads 1` and the default;
  - on the four maps, `vvis_occluder_prove.py` (step 3, the independent implementation) exits 0 on every pair the C++ pass leaves removed. Fightspace is sharded;
  - `vvis_occluder_check.py` still prints 0 (smoke test);
  - vis time is measured with `pwsh .agents/scripts/vvis_cpu_time.ps1 -Extra '-threads','1'` on d1_trainstation_03, and interleaved with `vvis_pvs_compare.py` on the others.

**Step 5: default-on.** Size: small.
- Changes:
  - the flag becomes the default, with `-nooccluders` as the opt-out (`-occluders` is still accepted);
  - the suites' plain-flow cases pass `-nooccluders`;
  - the VVIS comparison harness passes `-nooccluders` on the leg compared with the SDK reference;
  - help text and docs; a one-line README note.
- Acceptance: `bash .agents/scripts/run_suites.sh` passes; `run_suites.sh --only compare_vvis` passes; on the four maps the default run equals the step-4 `-occluders` run byte for byte.
- Precondition: steps 1-4 landed, and the section 8 decisions made.

## 5. Holes found by the reviews, and how the plan answers each

| Hole | Severity | Answer |
|---|---|---|
| Flow windows not supersets: chop sliver, separator band and amplification, `CONTAIN_EPS`, `BasePortalVis` (all three designs; `refute_restructure` #1) | critical | Closed by construction: the prover never reads windows (step 4). |
| `.prt` vs leaves: 0.196 overshoot, 0.1 slivers, deleted tiny portals, 4.1e-3 plane offsets (`refute_proof` R2, R3; `refute_restructure` #11) | high | Closed: facets come from tree planes (step 3/4). The thin opening VBSP deleted still exists between leaves, so the prover finds the clear line and restores the pair. |
| C1 window error budget unsound (`refute_restructure` #1) | critical | Rejected (section 7). |
| 3D skybox reads the sky_camera row (`refute_exact-checker` H2, `refute_restructure` #2) | critical | Closed: step 2d (an exclusion), enforced again in step 4. |
| Water reflections reuse the main row (`refute_exact-checker` H3) | high | Closed relative to R0: reflection restore rule (step 4). Cost: possibly most candidates on water maps (measured). |
| Static props listed by collision hull (`refute_restructure` #3); detail props by origin (`refute_proof` R4) | high | Closed: Target extents (steps 3/4). |
| Near plane: the eye sits 8 below a ceiling, R_near 11-15 (`refute_restructure` #4, #14) | high | Closed if decision 1 is taken: R_near in the prover. Otherwise scoped out and documented. |
| CPU dplane face cull (`refute_proof` R1, `refute_exact-checker` H5) | high (latent) | Closed: step 2b, and in the prover. |
| `m_AllowedVerts` (`refute_exact-checker` H1; `refute_restructure` #10) | high | Closed: step 2c, and engine triangles in the prover. For the record, VBSP's snap (`disp_vbsp.cpp:442-512`) means this repo's own BSPs were not exposed. |
| Materials: `$ignorez`, `$wireframe`, `$flags`, `MaterialModify`, `$no_draw` proxies, fallbacks, `$fallbackmaterial`, nested `$nocull` (`design_proof` §6, `refute_proof` R6, `refute_restructure` #5, #6) | high | Closed as far as an audit can: step 2a. Runtime content differing from the compile's: decision 5. |
| Primitives not checked (`refute_proof` R5, `refute_restructure` #9, measured 47 faces) | medium | Closed: step 2b, and the triangle-edge ∂Σ in the prover. |
| Drawn-ness unproven; needs L everywhere; circular final-row check (`refute_exact-checker` H4, H7; `refute_restructure` #8; `refute_proof` R9) | medium-high | Closed: §3.3 boxes plus fixpoint (step 4). |
| V1 containment with M or the leaf clip unspecified (`refute_exact-checker` H6) | medium | Does not arise: no M, no leaf clip, plain shafts. |
| 3D wall skip false in projection (`refute_restructure` #7) | medium | Replaced by prism-solid fusion, proven in §3.2. |
| Induction not well-founded (`refute_proof` R7) | medium | Not needed: direct per-pair proof plus fixpoint. |
| Rasterizer watertightness across shaders (`refute_restructure` #15) | low | Closed: same-shader gluing (step 2b). |
| Sewing needs bit-exactness (all three designs) | high | Closed by step 1's REA result, or by no sewing in the prover. |
| Closed areaportals without a door (`refute_exact-checker` H8) | low | **Not closed.** Stated as a mapping assumption; stock already shows void there. |
| Checkerboard solid corners (`refute_exact-checker` H9) | low | Covered by the stability convention (§1.2); measure zero. |
| Interval error model too optimistic (`refute_exact-checker` H10) | low | Local coordinates plus exact fallback; cost measured, not assumed (step 3). |
| Offline exact-rational verification costed 10-100x too low (`refute_proof` R8, `refute_restructure` #13: 14.8 ms per hull in `Fraction`) | low | That gate is rejected. The independent Python prover runs intervals with an exact fallback, sharded. |
| PAS, server PVS, AI, VRAD and bspwalk tier A / #102 consume the new PVS (`refute_restructure` #12, `design_proof` E8) | scope | Decision 2. #102 must keep the dumped witness faces (step 4). VRAD loses nothing: the transfers it culls are blocked straight lines that its own tracer also blocks, as far as its opacity agrees with M (it treats more as opaque). |
| `refute_proof` R10 ("detail splits the tree") | n/a | Wrong. Detail brushes sit in non-solid leaves (`occluders.cpp:6-8`, checker `in_solid_brush`). |

## 6. What remains unproven, and whether default-on is honest

After steps 1-4, the following are still assumptions:
- **M.** The material table is an audited model of third-party shader code, written twice and mutation-tested. It cannot be derived from the BSP. The doc must say "proven under the audited material model", never just "proven".
- **The engine model** holds per audited binary. Other branches (GMod, CS:S, Mapbase forks) are covered only if step 1 is repeated on them (decision 4).
- **S** and the **stability convention**, both shared with stock.
- **Section 1.4's exclusions**: dynamic entity extents, non-render consumers, closed areaportals without doors, raster cracks at non-shared junctions (the flush-wall drops depend on accepting these), and runtime content that differs from the compile's.
- **The default flow's own completeness.** The theorem is relative to R0. `-occluders` makes nothing worse than the default flow, but it does not repair the default flow's 0.01-scale losses or VBSP's deleted tiny portals. A conservative flow is a separate issue if the owner wants an absolute claim.

Honesty of default-on:
- With the post-pass, and with these named in the doc, default-on is honest: every pair `-occluders` removes beyond the default flow carries a machine-checked proof under a written model.
- Without the post-pass it is not honest: the evidence is 576 samples per pair, and the sampler shares the model errors that step 2 fixes.
- Cost, for the owner's eyes: vis runs the flow twice plus the prover. The occluder flow alone costs about 1.2-3.3x the plain flow on the HL2 maps (coast at the top, since item 1) and about 17x on fightspace3 merge (393 s against 22.5 s, idle box). The prover's cost is unknown until step 3.

## 7. Rejected, and why

- **One convex occluder in exact arithmetic** (`design_restructure`'s brief). It discards 70-82% of opaque faces and 88-95% of their area (`comp_stats2.py`), plus every flush-wall drop, and fixes none of the real gaps.
- **A window-level certificate only** (`design_exact-checker`'s V1, `design_restructure`'s C5 certifier) as the route. It is sound relative to windows that are not supersets (D0). Its kernel survives as the prover's planar certificate.
- **A conservative flow plus BSP-derived portals** (`design_proof` F1-F4 and N2/N3) as the route. It changes every map's default lump, needs chain completeness for visclusters (unknown), and still needs every engine-model fix. The prover gives the same guarantee for occluder drops without touching the default flow.
- **C1's eps_n·(3 + D/g) budget and prism thickening.** Unsound under separator amplification (counterexample: an error of 0.234 at the slab where the budget says 0.045).
- **C10's in-plane window growth and C5's eps_R = 1e-7.** Contradicted by the measured stick-out, and unable to recreate deleted portals.
- **C2's 3D wall skip.** Its argument is false in projection on tilted walls. Prism-solid fusion replaces it.
- **Directed rounding via `fesetround`.** It needs `fenv_access` across the file. Outward `nextafter` intervals and exact predicates give the guarantee without that cost.
- **Offline exact-rational re-verification of every certificate** (C6/C13). Tens of CPU hours on fightspace3. The independent interval prover replaces it.
- **"The player hull gives near-plane clearance"** (`design_restructure`'s C8 option A). False under ceilings: the eye sits 8 units below them.
- **REA as the only route to E3'.** A written float error bound for the same formula is enough. REA is needed only for sewing.
- **Dropping the flatness cap** (V1). It makes the dplane-cull hole reachable. The cap stays as a cost limit, with the dplane rule added.
- **Sampling as evidence, and `OCC_VERIFY`.** Sampling becomes a smoke test for lemma errors shared by both prover implementations. `OCC_VERIFY` is superseded.
- **Farkas checking for `vvis_chain_line.py`.** It is not on this route's trust path. It matters only for `docs/vvis_mergeflow.md`'s diagnostic claims.

## 8. Decisions that are the owner's

1. **Near plane.** (A) R_near = 16 in the claim: every camera, players under ceilings included, is covered up to 21:9 at the SDK FOV cap; it costs the pairs whose only blockers sit within 16 units of a cluster (step 3 measures it). Recommended. (B) Scope near-plane clipping out, as stock does for structural walls; a player in a detail-ceilinged vent may then see void instead of the room above.
2. **Non-render PVS consumers.** (A) Accept that default-on also tightens entity transmission and its side effects (dynamic lights, render-to-texture shadows and NPC wake-up behind detail walls), but build the PAS from R0 so sound routing is unchanged. Recommended. (B) Accept the PAS change too. (C) Keep `-occluders` opt-in for that reason.
3. **The sub-pixel class.** (A) Accept the open-set convention and raster cracks at non-shared junctions: a crack that showed the room behind now shows the previous frame. The flush-wall drops depend on this. Recommended. (B) Require a μ margin on every junction; flush-wall drops go.
4. **Engine branches covered.** Which binaries step 1 audits: SDK 2013 MP x64 only, or also SP, GMod, CS:S. Default-on is stated as proven only for the audited ones.
5. **Material scope.** Accept the whitelist's loss of occluders (step 2a measures it), and the assumption that the runtime resolves the same VMTs as the compile (no `custom/` overrides, `sv_pure` content).
