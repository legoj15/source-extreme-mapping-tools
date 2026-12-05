# #192: from "sampled" to "proven" for `vvis_optix -occluders` (restructure angle)

Read-only design. Source read in full: `src/utils/vvis/occluders.cpp` (master 51d0de9b), `docs/vvis_occluders.md`,
`docs/vvis_mergeflow.md`, `.agents/scripts/vvis_occluder_check.py`, the call sites in `flow.cpp` and `mergeflow.cpp`,
VBSP's portal construction (`src/utils/vbsp/portals.cpp`). New measurements made here, with read-only scripts:
`C:/Users/legoj/AppData/Local/Temp/claude/s/588920680145/scratchpad/d192/comp_stats2.py` and
`C:/Users/legoj/AppData/Local/Temp/claude/s/588920680145/scratchpad/d192/prt_plane_off.py`. They ran on
`tests/out/issue97/d1_trainstation_03`, `tests/out/issue97/fightspace3_novc` and
`tests/compare/maps/cpu/fightspace3_unittest`, plus `vvis_occluder_stats.py faces` on two of them.

## 0. Bottom line

1. **I push back on the angle.** "Drop only when one convex occluder holds the whole shaft cross-section, in exact
   arithmetic" fixes nothing that is actually open, and it costs most of the test's reach. The present planar test
   already has the structural shape the angle asks for. It drops a window only when a watertight union holds the
   shaft's cross-section C with a positive margin: faces are joined only along bit-identical shared edges, C must stay
   EPS_COVER from every outline edge, and the test is run both ways. The double-precision arithmetic inside it is not
   the weak point either. Every margin (0.05, 0.1, 0.011, 0.1) is at least 10^5 times the double rounding at map scale.
   The real gaps are elsewhere:
   - (i) the error between the flow's windows and the engine's own geometry, which is not budgeted and can exceed the
     margins in grazing configurations (measured below);
   - (ii) two places that are exact with no margin and depend on rounding (the leaf-wall skip and the floating-point
     hull);
   - (iii) the displacement path's model of the engine (bit-exact seams, the float32 evaluation order, no LOD);
   - (iv) engine and rendering assumptions that no arithmetic can settle: the material system, the near plane,
     secondary views such as water reflections, and back-face rules.

   Restricting the test to single convex faces would discard 70-82% of the opaque faces and 88-95% of the opaque area
   (that much sits in multi-face components), and every flush-wall drop as well.
2. **The present design can be made provable, but only relative to stated engine assumptions.** "Proven" in the
   owner's sense ("no sight line exists, not just none found") is reachable for the arithmetic and the geometry. It is
   not reachable for:
   - the material system: it can be checked against Valve's shader source, not proven;
   - secondary views that reuse the main view's PVS (water reflections, possibly projected-texture shadows): that is an
     owner decision;
   - the displacement seams, until the engine binary's displacement code is shown to compute bit-identically to the
     model in `BuildDispMember`. Until then the seams have to go.
3. **Recommended structure:** the fast test (today's, with the fixes in section 5) returns a certificate for each drop.
   An independently written certifier in outward-rounded interval arithmetic re-proves every positive in-process
   (drops are 0.3-2% of tests). An offline exact-rational verifier re-proves the dumped certificates as a release gate.
   The sampled checker stays as a smoke test for logic errors. This puts the proof's weight on a small statement that
   can be reviewed ("these predicates, these margins, these assumptions"), not on sampling.

## 1. What has to be proven: the engine's notion of "visible"

The PVS is per cluster. The engine draws a leaf (its face list, its displacements, and the entities whose boxes touch
it) when the leaf's cluster is in the camera cluster's row. The camera cluster is the cluster of the leaf that holds
the view origin; a camera in a solid leaf (cluster -1) draws everything. So the claim to prove, for every pair (A, B)
that `-occluders` removes, is:

> **(V)** For every point a in the closure of A's non-solid leaves (anywhere a camera can be: player eye, spectator,
> noclip, `point_viewcontrol`, `point_camera`) and every point b in the closure of B's non-solid leaves (anywhere a
> drawn surface or an entity's geometry can be), the segment ab is *blocked both ways*. That means either it passes
> through the interior of a solid leaf, or it contains
> - a point x of an opaque drawn world surface whose drawn front faces a, with |x - a| >= R_near, and
> - a point y of one whose front faces b, with |y - b| >= R_near.

R_near = zNear / cos(phi), where phi is the angle from the view axis to a corner of the frustum (the near rectangle's
corner radius). Any point of the ray to b at distance >= R_near has view depth >= zNear. zNear is the client's
`VIEW_NEARZ`; it is not in this repo, and I believe it is 7 (unverified). That gives R_near of about 11 units at 4:3
FOV 90 and about 13 at 16:9.

Why (V) is enough, and why no induction is needed: take a camera at a and a pixel whose ray reaches b. Let y* be the
nearest front-facing opaque surface point along that ray with view depth >= zNear; it exists because of x. Every
front-facing point before y* lies closer than R_near, so the sub-segment (a, y* - epsilon) is not blocked from a's
side. By (V), applied to that sub-segment, cluster(y*) is in Row(A), so y*'s face is drawn and hides b. Rasterizing
bit-identical shared edges is watertight, so a line-level block is also a pixel-level block. The converse gap does not
matter: a crack thinner than a pixel is already a hole in the line model.

"Blocked from a's side" alone would be enough for each row. Both ways is required because
`CompressAndCrosscheckClusterVis` keeps a pair only when both rows contain it (`occluders.cpp:14-23`, doc "Why both
directions").

The theorem the redesign should prove is:

> If the flow without `-occluders` is complete (B0, B1 below), then with `-occluders` every removed pair satisfies
> (V), under assumptions E1-E9.

**Base assumptions (stock VVIS, not ours to prove):**
- **B0**: the flow walks the cluster chain of every sight segment. Stock already fails this where VBSP drops a tiny
  portal (`portals.cpp` `WindingIsTiny`).
- **B1**: at each step, the segment's crossing with the engine's portal lies within eps_n of the flow's window, taken
  as a 3D polygon. Measured here: the .prt windows *overshoot* the engine's dplane leaf walls in-plane by up to 0.196
  (VBSP chops portals with a 0.1 "on" epsilon, `portals.cpp:423`; overshoot is a superset, so it is safe). They sit
  off the wall plane along its normal by up to eps_n = 4.1e-3 on non-axial walls and 4e-7 on axial ones (section 4).

**Engine assumptions** (each one tagged with how it could be established):
- **E1 material opacity.** A world face whose shader is in `ShaderIsOpaque` (`occluders.cpp:461`), with none of the
  keys in `s_MatRules` (`:492`), draws every pixel opaque. Also: the runtime resolves the same VMT that the compile read
  through `-game` and the map's pak. *Established by* reading the SDK 2013 `stdshaders` source (blend and alpha-test
  enables per flag), plus a stated scope: the same game, sv_pure, no client material overrides.
- **E2 front side.** A planar face is drawn from the side of `dplanes[planenum]` when its fan turns clockwise seen from
  there, and a displacement is drawn from the base normal's side when its flat cells turn clockwise (hardware cull
  mode). The engine's CPU back-face test on the dplane, with its epsilon, must not cull a face whose plane the camera is
  in front of by more than the side margin. *Established by* one in-game probe (`sdk2013mp-ingame-probe` recipe): a
  one-sided card on an odd and an even plane, screenshotted from both sides, plus a card whose vertices are 0.25 off
  its plane.
- **E3 triangulation.** A planar face is drawn as triangles on exactly its float vertices. The proof does not need a
  fan (any triangulation whose triangles all turn clockwise works), but the "all fan triangles clockwise" check is only
  sufficient for the fan. A displacement is drawn at full grid resolution, two triangles per cell, on vertex positions
  identical to `BuildDispMember`'s float32 model (`:1140-1191`), uploaded unchanged. *Established by* REA on
  `engine.dll` (x64 and the legacy x86 build): `CCoreDispInfo::GenerateDispSurf` instruction order, scalar SSE with no
  FMA and no x87, and no runtime LOD or re-tessellation.
- **E4 drawn when listed.** A face listed in a non-solid leaf's face list is drawn whenever that leaf's cluster is
  visible (frustum and back-face aside), and a displacement is drawn in every leaf its bounds touch. *Established by*
  engine reading (REA) or accepted as stock behaviour.
- **E5 camera clearance.** No camera comes within R_near of an opaque surface it looks through. Stock VVIS makes the
  same assumption for structural walls; the player hull (16 units sideways, 8 vertically) and collision provide it for
  players only. Spectators and noclip break it for stock VVIS too. *Owner decision* (section 5, C8).
- **E6 direct views only.** The PVS is consulted only for views whose camera position is the real one. Water
  reflections that reuse the main view's PVS (I believe Source does this; unverified) show detail-hidden geometry the
  occluder build no longer draws. That is a new defect class. *Owner decision*: cannot be proven away inside vis.
- **E7 closed areaportals are covered by a drawn door** (mapping rule; a closed areaportal without a door is already a
  map bug).
- **E8 input ranges.** Coordinates are within +-16384 (MAX_COORD) and the .prt parses to finite doubles. *Checked* at
  init (proposed).
- **E9 solid blocks.** A segment through a solid leaf's interior is blocked. This is the stock VVIS assumption, and it
  is what the leaf-wall skip ultimately relies on.

## 2. Every decision that drops a window or a pair

Status: (a) provable as written, with the stated bound; (b) provable after the named change; (c) not provable in its
present form (the counterexample shape is given).

### 2.1 Global (the flow around the test)

| # | Where | Claim it rests on | Arithmetic | Status |
|---|---|---|---|---|
| G1 | `flow.cpp:865-874`, `mergeflow.cpp:872`, `:898`: T is neither marked nor flowed past | Lines through the chain S, W, T are exactly the sight segments that use this chain; a segment blocked on its W-T piece is blocked | n/a | (a): a and b lie outside the W-T piece, so blocking the piece blocks ab |
| G2 | Windows passed in: S (re-chopped source), W (`prevstack->pass`, or S on the first step; the merged hull `Wd` in mergeflow), T (`stack->pass`) | They contain every crossing (B1) | double, `ChopWinding` keeps points within `ON_VIS_EPSILON` 0.01 (superset); degenerate separators skipped (superset); a 12-point overflow keeps the unclipped winding (superset) | (a) relative to B1. The B1 error eps_n is **not budgeted** by the test: see P6 |
| G3 | A drop at p changes `portalvis[p]`, which other bases' flows use as their mightsee (`flow.cpp:778-784`) | If every line through p to q is blocked, then every line base...p...q is blocked (a sub-piece) | n/a | (a) |
| G4 | Cross-check symmetrizes the rows | Each row is a superset of {B : some segment is not blocked both ways} | n/a | (a) |
| G5 | Per-cluster filters: `s_Fwd`/`s_Rev` side prefilter `:2167-2178`; disp listing by box and `portalsReach` `:2431-2471`; `UseBoxMeets`; `g.bb2` rejects | They only skip tests | n/a | (a) monotone: a skipped test can only keep a window |

### 2.2 Planar path (`Occluders_Block` `:2536-2592` -> `CoverOneWay` `:1453` -> `CoverCommon` `:1375`)

| # | Where | Exact claim | Tolerance / arithmetic | Status, counterexample, fix |
|---|---|---|---|---|
| P1 | `ClassifyMaterial` `:528`, `s_MatRules` `:492`, `ShaderIsOpaque` `:461`, `CleanNumber` `:571` | Opaque wherever drawn (E1) | Key presence anywhere in the material counts against it; only a clean number reads as "opaque" | **(c) as mathematics**: it is a model of Valve's shaders. It can be *validated* against the stdshaders source, never proven from the BSP. Gap: no collision check. An opaque face of a non-solid brush (`%compilenonsolid`, or a detail brush the player walks through) lets a camera inside or within R_near (E5): see C8 |
| P2 | Leaf-list filter `:2030-2045` | Only faces the engine draws (E4) | exact | (a) given E4 |
| P3 | Face flatness `:2073-2077` (`EPS_SLAB_MAX` 0.5) and fan winding `:2078-2085` | The drawn triangles lie within the slab [dlo, dhi] and project one-to-one (every fan triangle clockwise from the front, so the triangles form a graph over the polygon) | `Dot` in double on float inputs, error about 1e-11; `SlabDelta` pads by 1e-6 (`:776`) | (a). One pitfall: `t > 0` / `t < 0` on a double cross product. A barely-folded fan triangle with true sign + and computed 0 counts as "zero area" and is allowed. Its area is about 1e-9, so nothing is lost physically, but a proof needs an exact sign. Fix (b): exact orient3d (Shewchuk) or an error-bounded filter in which "unsure" means unusable |
| P4 | `BuildPlaneComponents` `:937-1042`: join only along bit-identical, opposite, unique edges | The union of the projected faces has its boundary inside the outline, and the surface over it is continuous (shared float vertices make watertight triangles) | exact bit comparison of float inputs | (a). The argument: along the slab passage of a line, which stays more than EPS_COVER from the outline, a continuous sheet of faces can be followed across shared edges, and the intermediate value theorem gives a crossing from the front. This holds even when faces of one component overlap |
| P5 | Side tests `AllBeyond` `:1391`, `:1395`: S and W more than `EPS_SIDE`+delta in front, T as far behind | Each line crosses each slab plane once, between W and T, front to back | margin 0.05 against about 1e-11 rounding | (a) for the windows as given. With B1's eps_n (up to 4.1e-3) the margin still dominates. But the engine's CPU back-face test reads the **dplane**, not the slab: when every vertex lies on one side of the dplane (dhi < 0), a camera can be in front of the slab and behind the dplane by up to 0.45 and get the face culled. That is inside R_near, so E5 covers it; without E5 it is a hole. Fix (b), free: also require S and W to be in front of the dplane by the margin |
| P6 | `CrossSection` `:1343` (both slab planes) and the second section `:1411-1419` | proj(conv(S u T) n slab) n proj(conv(W u T) n slab) contains every line's passage | crossing points in double; `Hull2` | **(b)**. Two separate problems. **(1) The window error is not budgeted.** A true crossing on a window that is off by eps_n along the normal moves the cross-section point by up to eps_n * (3 + D/g), where D is the largest vertex-pair distance and g = min(d_S - d_T) >= 0.1. Shape: S and T each clear the slab by about 0.05 and lie 100 apart sideways (a grazing chain past a detail wall whose portals are non-axial). With eps_n = 4.1e-3 the true C sits up to 4 units outside the computed C, 40 times EPS_COVER, so a line can pass the outline the test said it stays 0.1 from. Fix: compute r = eps_n_max(S, W, T) * (3 + D/g) per window triple (all the terms are already at hand) and keep the window when r >= EPS_COVER; or thicken the windows into prisms of +-eps_n (4x the crossing points; only needed when r is large). **(2) `Hull2` (`:260-308`)** pops on a floating-point `Cross2 <= 0`. Near-collinear triples can drop a true hull vertex, and nothing bounds the loss when the two neighbours are very close. The pre-filter (`:263-287`) is provably safe (it drops only beyond 1e-7·ext², 10^8 times the rounding). Fix: Shewchuk's adaptive orient2d in the chain; same speed when the triple is not degenerate |
| P7 | Leaf clip `:1427-1432`, leaf polygon `:2188-2228` (bounding lines moved out by sd·abs(cos), `:2200`) | When the cluster is one convex leaf L, the passage lies in proj(L n slab) | `ClipLeft` in double; the leaf lines come from float dplanes | (a) **in the engine model**: true crossings are inside the dplane leaf exactly, whatever the .prt says. The .prt windows overshoot L by up to 0.196 (section 4); the clip trims exactly that overshoot, and it is safe because the windows are supersets. The rounding shave of `ClipLeft` (about 1e-10) is covered by the margins |
| P8 | Area guard `:1437` (`< 1e-6`, keep) | n/a | n/a | (a) conservative |
| P9 | Bounds pre-check `:1467-1470` (`EPS_BOUNDS` 2e-3 with the leaf) | Only a rejection | n/a | (a): the outline test decides; anything beyond the bounds is caught by P10 |
| P10 | Outline test `:1476-1489` with the wall skip built at `:2229-2253` ("<= 0.0", no tolerance) | No counted outline edge within EPS_COVER of C; skipped edges lie on or outside L, and C is inside L | `SegHitsGrown` with grow 0.1, a superset of the grown polygon; the skip is a double comparison in the projected 2D frame | Counted edges: (a), with a 0.1 margin against at most about 1e-6 rounding. **Skipped edges: (b).** The skip predicate is evaluated in a projected frame (basis from `MakeBasis`, irrational), so an edge 1e-12 *inside* the leaf can compute as "on the wall" and be skipped: a 1e-12 slit treated as closed. The comment at `:2242-2243` concedes this ("in the order of 1e-12"). Physically nothing, but not a proof. Fix: decide the skip in 3D on the float inputs with an exact predicate, sign(n·a - d) exact (the products are exact in double; sum with a two-sum or an expansion), so an edge counts as on the wall only when it truly is. Walls square to P then compute exactly, and flush walls stay (`hall_detail_flush`) |
| P11 | Centroid in a face `:1492-1503` (`PointInConvex`, slack +1e-7) | One point of C is in the union, and C does not cross the outline, so C is inside the union | double | (a). `PointInConvex` on a non-convex face tests its kernel, a subset (conservative). The +1e-7 outward slack is harmless: from such a point, a path of length 1e-7 inside C reaches the union without crossing an outline edge |
| P12 | Both directions `:2562-2586` (a different component may serve) | Every line is blocked going each way | n/a | (a) |
| P13 | Shape cache `:1459-1462`, keys `:2185-2187` | C depends only on (frame, sd, leaf polygon, window triple), reset per direction `:2535`, `:2565` | exact key equality | (a). The removed-edge list is per use and not cached |

### 2.3 Heightfield path (`:2605-2623` -> `HeightfieldBlocks` `:1633`)

| # | Where | Exact claim | Tolerance / arithmetic | Status, counterexample, fix |
|---|---|---|---|---|
| H1 | `BuildDispMember` float32 model `:1140-1191` | The engine draws exactly these vertex positions (E3) | float32 operation-for-operation copy of `GenerateDispSurf` | **(c) until E3 is established.** The model's own evidence: on d2_coast_11 the float32 model sews 128 shared edges and leaves 9 open. The double model left 5 of them under 0.01 apart, which is VBSP's sewing residue on seams VBSP meant to close, and 5 more 0.05 to 54 apart. That proves two float evaluations of "the same" vertex can disagree. If the engine binary evaluates differently (another build, /fp:fast reassociation, FMA, x87 in the 32-bit build), the positions differ by ULPs. What is wrong then is H3 (EPS_LATERAL is an unproven bound) and H4 (seams). Fix (b): establish E3 by disassembly; or replace EPS_LATERAL with a rigorous per-vertex bound gamma_k · sum of abs(terms) for any reassociation (computed at init; at most about 0.08 at map edges, typically < 1e-3) and give up the seams |
| H2 | Winding `:1211-1213` | The front is the base normal's side (E2) | double turn of float points | (a) given E2 |
| H3 | Cell margin `:1214-1226` (`2 EPS_LATERAL(abs(e1)+abs(e2)) + 4 EPS_LATERAL^2 + EPS_CELL`) | The cells stay strictly convex and turn one way under any move of each vertex <= EPS_LATERAL, so the projection is an immersion | double | (a) *if* the engine-vs-model error is <= EPS_LATERAL (H1). Otherwise (c) |
| H4 | Sewing `:2355-2400` (corners within 0.01 to find candidates, then **bit equality** of every edge vertex `:2382-2388`) | The drawn seam has no crack | exact on modelled floats | **(c) as written**: equality of the *model's* bits is not equality of the engine's bits. Shape: two members whose shared vertex the model reaches through different operation sequences (A via `edge0*i`, B via `step*j`). The engine (another compiler or float model) rounds one of them an ULP differently, which opens a crack of about 0.001-0.002 at |coord| near 8-16k. Lines through the crack see the dropped cluster. Fix: E3 established (then (a)), or no seams (every member its own group) |
| H5 | Overlapping quads -> singletons `:2405-2415` | n/a | n/a | (a) conservative |
| H6 | Hull bounds and outline `:1640-1667` (EPS_COVER) | The projection P of conv(S u T) crosses no outline, so the layer count changes only at layer crossings | double; margin 0.1 against EPS_LATERAL plus eps_n | (a) given H1, and given eps_n + EPS_LATERAL < 0.1 (true: 4.1e-3 + 0.01) |
| H7 | Centre over a cell `:1679-1701` (ungrown cell, slack 1e-7) | n >= 1 everywhere over P | double | (a), same argument as P11 |
| H8 | S, T above `:1707-1716` via `SideOfSurface` `:1575` (cells grown by EPS_GROW, heights against cell max + EPS_H) | n = 0 at S and T | double; EPS_H 0.1 against the position error and eps_n | (a) given H1. The per-cell min/max holds for either diagonal, so the engine's diagonal choice does not matter, but full resolution does (E3, no LOD) |
| H9 | Q planes `:1733-1813` (7 fractions plus the highest grid point; gap > 4 EPS_SIDE), under the surface by EPS_H | n >= 1 on conv(S u T) n Q | double; the section points are hull points matched back by exact equality (`:1802-1808`, sound: `Hull2` returns copies) | (b): the same grazing amplification as P6. A point on Q moves by eps_n·(3 + D/g_Q), and g_Q >= 0.2·min(f, 1-f) can be 0.025, so for non-axial portals the shift can exceed EPS_H. Fix: the same r check against EPS_H, skipping that Q when it fails |
| H10 | W in place of S `:2612` | Lines through S, W, T cross W and T | n/a | (a) |
| H11 | Branch points: 5 or more cells around a multi-member corner (angle sum 720°) | the layer-count argument | n/a | (a) for every line not through the branch vertex. A line exactly through it is the limit of blocked lines; the surface is closed, so it meets the surface. Worth one sentence in the header |

## 3. What the angle would cost ("single convex occluder, exact, quantized")

Numbers from `comp_stats2.py`. The components are built exactly as `BuildPlaneComponents` builds them: opaque by the
checker's table, listed in a leaf, within 0.5 of the plane, fan clockwise.

| Map | Opaque drawn planar faces | Components (single-face) | Faces in multi-face components | Opaque area in multi-face components | Largest component |
|---|---|---|---|---|---|
| d1_trainstation_03 | 4,207 | 1,793 (1,278) | 69.6% | 88.2% | 156 faces |
| fightspace3_unittest | 31,656 | 12,341 (8,768) | 72.3% | 91.8% | 597 |
| fightspace3_novc | 31,297 | 8,827 (5,585) | 82.2% | 95.1% | 1,465 |

A single-convex-face rule could only use the 8-12% of the opaque area that is in single-face components, plus a
multi-face wall where C happens to fit inside one of its faces. VBSP splits detail walls at T-junction fixes and BSP
planes, so that is rare.

The rule would also lose the flush-wall drops unless it keeps the wall skip. On d1_trainstation_03, 59,646 of the
143,291 outline edges listed for single-leaf clusters lie on an axial leaf wall (within 0.02) and are skipped: the skip
carries a large part of the planar test.

Converting this into lost pairs needs a mutant build, which this task did not allow. My expectation is that most of the
57-86 (trainstation) and 2,135 (fightspace3) removed pairs would go.

Quantizing the inputs buys nothing either. Face vertices and planes are already exact floats, window vertices are exact
doubles, and the decisions that matter are bit comparisons (P4, H4) or are protected by margins 10^5 times the
rounding. **What should replace the angle is not a narrower test but a certified one** (section 5).

## 4. New measurements (read-only)

- **.prt windows against the engine's leaf walls** (single-leaf clusters, tree-path dplanes):
  - In-plane overshoot outside a wall: d1_trainstation_03 axial at most 4.1e-7, non-axial at most **1.85e-2** (906
    vertex/wall pairs > 1e-4); fightspace3_novc non-axial at most **0.196**; fightspace3_unittest non-axial at most
    4.7e-4. VBSP's portal chop keeps points within 0.1 of a plane as "on" (`portals.cpp:423`; base windings 0.001,
    `:348`), so overshoot is by construction and is a superset. It is safe, but it means **the windows are not on the
    leaf boundary**: every argument must take "inside L" from the dplanes, as P7 does.
  - Normal offset of the .prt vertices from the wall plane they lie on: axial at most 4.1e-7 (text rounding); non-axial
    at most **3.6e-3** (d1_trainstation_03), **4.1e-3** (fightspace3_novc); median about 5e-4. This is eps_n in B1,
    and it is what P6 and H9 do not budget.
- **Slab** (`vvis_occluder_stats.py faces`): d1_trainstation_03 has 4,220 faces, the farthest vertex 0.180 off its
  plane, the thickest centred half-slab 0.090. fightspace3_unittest has 31,815 faces, 0.118 and 0.073. EPS_SLAB_MAX 0.5
  never binds on these maps.
- **Wall skip near portals:** of the skipped on-wall edges, 4,301 axial and 49 non-axial (d1_trainstation_03) lie
  within 0.02 of a portal of the same leaf on the same plane. They are sound under P7's engine-model argument (true
  crossings never leave the dplane leaf). Under a pure .prt model they would not be, which is why the theorem has to
  be stated in the engine model.

## 5. Proposed changes

Every change keeps the present structure. Each line gives what it fixes, its cost, and what it loses.

- **C1. Window error budget (fixes P6, H9).** At init, measure eps_n per portal: the largest distance of its .prt
  vertices from the dplane of the wall it lies on, plus the flow's double-rounding bound (1e-9 is ample). For multi-leaf
  clusters use the node plane the portal lies on. In the test, compute r = eps_n·(3 + D/g) per window triple and per
  Q, and keep the window when r >= EPS_COVER (planar) or >= EPS_H (Q). Cost: a few flops per tested component (D and g
  come from the side tests already done); init negligible. Loss: grazing triples on non-axial portals only. On axial
  portals r <= 4e-7·(3 + 2·10^4) = 0.008, so nothing is lost there. Not measured; expected well under 1% of drops on
  the HL2 maps. Alternative if the loss is not small: thicken the windows (4x crossing points, about 1.5-2x occluder
  test time on fightspace, where the hulls are 70% of the test).
- **C2. Exact predicates where there is no margin (fixes P3, P6(2), P10).** Shewchuk's adaptive orient2d/orient3d (one
  public-domain file) for the fan winding, the hull chain and the wall skip. Move the skip test to 3D on the float
  inputs. Cost: about zero (adaptive predicates only take their slow path near degeneracy). Loss: about none; flush walls
  stay.
- **C3. dplane side test (fixes P5's back-face case without relying on E5).** Also require S and W to be in front of the
  face's dplane by EPS_SIDE (T behind it for the reverse). Cost: about zero. Loss: faces whose vertices all sit more
  than 0.05 off their dplane, only for windows within 0.5 of them.
- **C4. Input range check (E8).** At init, refuse `-occluders` when any face vertex, plane or portal coordinate lies
  outside +-16384, or is non-finite. This gives the error bounds of section 2 their domain.
- **C5. Certificate plus independent certifier (the structural core).** When `Occluders_Block` drops, it returns a
  certificate: (direction 1: comp id, shape; direction 2: comp id, shape) or (group id, which of S/W, Q index). A
  second implementation, written apart (another file, interval arithmetic with outward rounding via `nextafter` after
  each operation; no shared helpers with the fast path), re-derives the decision from the certificate: side tests,
  cross-sections with the eps_n prism or the r bound, exact skip flags, outline distance, centroid, and for groups the
  layer conditions. Uncertain means keep, and a counter is logged. Cost: drops are 0.3% of tests on
  d1_trainstation_02_hrcs exact (0.6 M of 184 M) and 2% on fightspace3 merge (1.6 M of 73.5 M); with interval
  arithmetic about 10x one cover computation and two components per drop, about 2-40% of the occluder test time
  (worst on fightspace). To be measured with `vvis_cpu_time.ps1 -Extra '-threads','1'`.
- **C6. Offline exact verifier (the release gate).** `-occluderdump` also writes the certificates and the window
  triples. A Python verifier in `fractions.Fraction`, exact on the double and float inputs, re-proves each certificate
  with zero numeric slack, keeping only the physical margins (EPS_LATERAL, EPS_H, eps_n). It also asserts E8.
  fightspace3 is 1.6 M certificates: shard it like the checker (`--shard K/N`). It is a gate for a default-on release
  and for any change to `occluders.cpp`, not part of every compile.
- **C7. Displacements (fixes H1, H3, H4).** First establish E3 with REA on the shipping `engine.dll` (x64, and x86 if
  it is still in scope). Disassemble `CCoreDispInfo::GenerateDispSurf` (or the engine's own copy) and confirm the
  operation order, scalar SSE, no FMA, and that positions go to the vertex buffer unchanged. If confirmed, H1, H3 and H4
  are (a) for that binary, and the doc must name the binaries. If not, or not established: (i) no seams, every member
  its own group; (ii) EPS_LATERAL replaced by the rigorous per-vertex bound. Loss under (i): every seam-dependent drop.
  `valley_disp_sewn`-like cases go, and on fightspace3 an unknown share of its 37 k displacement drops; measure with a
  mutant build before deciding. Also confirm that Source 2013 has no runtime displacement LOD.
- **C8. Near plane and collision (E5): owner decision.** Option A, recommended: accept E5 exactly as stock VVIS does for
  structural walls, and make it as strong as stock by excluding occluders a player can walk into. That means faces of
  brushes whose contents are not `CONTENTS_SOLID`/`PLAYERCLIP` (match face to brushside by planenum, texinfo and
  containment at init), and displacements with the no-hull-collision flag. Cost: init only. Loss: rare
  decorative-only geometry. Option B: put R_near (about 13 units) into the side margin for S and T. Loss is large and
  unmeasured: every drop with a window closer than 13 units to the occluder, which includes most first-step drops near
  a portal.
- **C9. Secondary views (E6): owner decision.** Water reflections (and any other view that reuses the main PVS) can
  show geometry hidden only by detail. This cannot be proven safe inside vis. Options: accept and document it; disable
  `-occluders` by default on maps with reflective water or glass materials (detectable from the material table:
  Water with reflection, `LightmappedReflective`, `func_reflective_glass`); or keep the flag opt-in on such maps.
- **C10. Doc and header.** Restate the theorem as in section 1 with B0, B1, E1-E9. Add the dplane-versus-slab rule,
  eps_n, the branch-point remark (H11), and the fact that the .prt windows are not on the leaf boundary (section 4).

## 6. What is proven afterwards, and under what

With C1-C6 and C10, plus C7 by route (i) or established E3, and C8 option A, every removed pair satisfies (V). The
conditions:
- **B0 and B1** (stock flow completeness; eps_n measured per portal);
- **E1** (the material model matches the stdshaders semantics for the shaders in the whitelist; same game and VMTs at
  runtime);
- **E2-E4** (front side, triangulation, drawn-when-listed; each confirmed once by an in-game probe or by REA);
- **E5** (camera clearance, as stock); **E6** accepted or handled by C9; **E7**; **E8** checked; **E9**.

The sampled checker stops being the evidence. It stays as an independent smoke test for errors in the proof itself:
a wrong lemma would be shared by the fast path and the certifiers, but not by its brute-force tracing.

Not proven, even after all of this:
- E1 is a model of third-party shader code. It can be audited, not derived.
- E6 is a semantic choice.
- B0 is stock VVIS's own unproven assumption; it already fails for VBSP's dropped tiny portals.

## 7. Compile-time cost

| Change | Cost |
|---|---|
| C1 (r check) | About 0 |
| C2 | About 0 |
| C3 | About 0 |
| C4 | Init only |
| C8 | Init only |
| C5 | +2% (HL2 maps, exact flow) to +40% (fightspace merge) of the occluder test, which is itself 19% of vis time on d1_trainstation_03 exact and the bulk on fightspace. Unmeasured |
| C1 with prism thickening (only if the r check loses too much) | About 1.5-2x the occluder test on open maps |
| C6 | Offline; minutes to tens of minutes per map |

None of this changes the default-off output. The no-flag lump stays byte-identical.

## 8. Tests that would fail if an assumption broke

Each one says what it protects and what breaks it.

- **eps_n budget (C1).** Run the `hall_slanted_far` fixture through `vvis_pvs_compare.py` with an edited portal file
  (`label=<bin>@<prt dir>`), T's vertices moved 0.003 along its normal toward the wall and the windows arranged to graze
  (both within 0.1 of the slab). It must keep the pair; today's build drops it if the true crossing escapes. Breaks if
  someone removes the r check.
- **Exact wall skip (C2).** A fixture with a detail wall 1e-3 short of a slanted structural wall (a real slit). It must
  keep the pair. A variant flush to the same wall within float exactness must drop it. Breaks if the skip goes back to
  a tolerance or to projected doubles.
- **Hull robustness (C2).** A selftest of the hull and the cross-section against exact-rational hulls on adversarial
  near-collinear point sets (Python verifier). It protects "computed hull contains the true hull" and breaks if
  someone swaps the predicate back.
- **Certifier (C5).** Run each fixture and the four maps with a fast-path mutant (EPS_COVER = 0, and the one-way planar
  test). The certifier must reject the bad drops (certifier-rejected count > 0, pair kept), and on the unmutated build
  that count must be 0. Breaks if the certifier shares code or a bug with the fast path.
- **Offline verifier (C6).** It must re-prove 100% of the certificates on every measured map.
- **E2.** In-game probe of a one-sided card on odd and even planes, screenshotted from both sides, plus a card off its
  plane by 0.25 with the camera between the dplane and the face. Breaks if the engine's cull convention differs from
  the model.
- **E3.** A REA instruction diff of `engine.dll`'s displacement builder against `BuildDispMember`. Breaks on a new
  engine build. A recheck should be scripted (the binary's hash goes into the doc), and any game update that changes
  `engine.dll` reopens it.
- **E1.** The checker's independent material table, the `rules` case and `--disable-rule` mutants (they already exist),
  plus a one-time audit table: shader x flag -> blending or alpha test, from the stdshaders source.
- **C8.** A fixture with an opaque `%compilenonsolid` detail wall closing a hall must keep the pair.

## 9. What I could not establish

- `VIEW_NEARZ` (zNear) and so R_near: the client source is not in this repo. I believe 7; unverified.
- Whether Source 2013's water reflection (and projected-texture shadow) views reuse the player's PVS. I believe
  reflections do; unverified, and it decides whether E6 is a real defect class.
- Whether the shipping `engine.dll` computes displacement vertices bit-identically to `BuildDispMember` (E3), and
  whether any runtime displacement LOD exists. This needs REA on the engine binaries; not done here.
- The engine's CPU back-face rule for world surfaces (plane test, epsilon, the `$nocull` handling). I recall a dplane
  test with a small epsilon; not verified.
- How many of today's removed pairs each change would cost. Every loss figure above is either a bound (r <= 0.008 on
  axial portals) or unmeasured; measuring needs mutant builds (not allowed here). The component and area shares in
  section 3 are geometry, not pairs.
- B1 itself: that the stock flow's windows contain every engine sight line's crossing to within eps_n. I only measured
  that the .prt is a superset in-plane (overshoot by construction) and off-plane by at most 4.1e-3 on three maps.
- Only three maps were measured (d1_trainstation_03, fightspace3_unittest, fightspace3_novc). d1_trainstation_02_hrcs
  and d2_coast_11 were not available compiled under `tests/`.
