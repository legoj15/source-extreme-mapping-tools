# #192 follow-up: from "sampled" to "proven" for `vvis_optix -occluders` (angle: an exact, independent verifier)

Read-only study, 2026-12-05, master at 51d0de9b. Sources: `src/utils/vvis/occluders.cpp` (all 2,682 lines), `flow.cpp` (ChopWinding, ClipToSeperators, the occluder hook), `mergeflow.cpp` (hooks, epsilons), `vvis.cpp` (cross-check), `docs/vvis_occluders.md`, `docs/vvis_mergeflow.md`, `.agents/scripts/vvis_occluder_check.py`, `.agents/scripts/vvis_chain_line.py`, `src/utils/vbsp/{faces,detail,prtfile}.cpp`. One measurement was run (a BSP read, section 3.1): `C:/Users/legoj/AppData/Local/Temp/claude/s/588920680145/scratchpad/d192/prim_check.py` and `prim_check2.py`.

## 0. Bottom line

- There are two different things you could call "proven", and only one of them is in reach cheaply.
  - **Window level (relative claim).** Every window the occluder test drops really has all of its lines blocked both ways. This can be proven for every single drop, inside vvis, while vvis runs. The cost is under 2% of vis time on all four measured maps (estimated, section 4.6). It is a certifying-algorithm design: the fast test stays as it is and names its witness (which component, which group). A separate, smaller checker re-proves that witness with outward-rounded interval arithmetic and an exact fallback. If the checker cannot prove the drop, the window is kept. Then `-occluders` is sound by construction relative to the flow, even if the fast test has a bug. I recommend building this first, whatever is decided about the default (V1, section 4).
  - **Pair level (absolute claim).** For a dropped cluster pair, no point of A's leaves sees any point of B's leaves. This is what "geometry never vanishes" really means. It cannot follow from window-level certificates alone. The window claim is relative to the portal flow's windows, and the base flow itself is not proven: `ChopWinding` loses a sliver up to `ON_VIS_EPSILON` (0.01) thick (section 3.2). With `-occluders` on, such a lost line can become a visible hole where the base flow hid it behind slack chains. Proving the pair claim needs an independent prover that works from the BSP alone (V2, section 5). It is buildable: a branch and bound over the pairs of points on A's and B's portals, with exact certificates. But its cost is not known, and on near-grazing pairs it can fail to finish. Then the pair has to be restored, or the gate fails. I could not estimate its cost better than three orders of magnitude without a prototype.
- **Recommendation for default-on.**
  - Build V1 and switch the fast path to the winding-number form of the planar proof (section 4.3).
  - Build V2 as the suite gate on the fixtures and the four maps, replacing the 576-segment sampling.
  - Measure V2 on d1_trainstation_03 (19 merge-flow pairs) before deciding whether it also runs inside vvis, as a post-pass with a deterministic budget that restores the pairs it cannot prove.
  - "-occluders on by default, proven" is honest only with V2 as that post-pass, or with the base flow's chop made conservative. Without either, the default would be "every drop certified against the flow's windows", which is weaker than "proven".
- **What can never be proven from the BSP.** The material rules (whether the engine draws a material opaque), what the engine does at run time (which triangles it draws, how it culls, its rasterizer), and camera placement (near-plane clipping for noclip cameras). These stay named assumptions, each with a test that fails if it breaks (sections 6 and 7).

## 1. What "visible" means, and the claim to prove

### 1.1 The engine model the claim is about

The PVS is a cluster-to-cluster table. The engine uses it as follows. These are assumptions about engine behaviour, not facts proven here.

- **E1. Views.** A view at origin o uses the row of the cluster containing o (the BSP tree descent, ties to the front child). A view whose origin is in a solid leaf (cluster -1) is assumed to draw everything. Other views take the row of their own origin, or draw everything: point_camera monitors, the 3D skybox camera, water reflection and refraction, and shadow-depth views. The water reflection is unverified (section 9).
- **E2. World faces.** A world face is drawn when any leaf in its BSP leaf-face list is in the row. Frustum and areaportal culling only remove more. They do not undo a blocker: the blocking point lies on the segment from the camera to the target, so it lies inside every frustum or areaportal cone that contains the target (argued in section 6, A6).
- **E3. Displacements.** Drawn when any leaf they are linked to is in the row. The engine links them by bounds, a superset of the leaves they touch.
- **E4. Back-face culling.** By winding. A triangle blocks only a line that meets it from its winding-front (clockwise as seen from the camera). `$nocull` materials draw both sides.
- **E5. Drawn triangles.**
  - A face without a primitive is drawn as a fan from its first vertex.
  - A face with a primitive is drawn with the primitive's triangle list (`PRIM_TRILIST`, `vertCount 0`, indices into the face's vertex cycle; `vbsp/faces.cpp:1464-1475`).
  - A displacement is drawn as its grid with CCoreDispInfo's alternating diagonals.
  - Positions are the BSP's float32 vertices for faces. For displacements, positions are what `GenerateDispSurf` computes, within `EPS_LATERAL` (0.01) of vvis's model.
- **E6. Rasterization.** Two triangles sharing an edge with bit-identical vertices leave no crack. A pixel ray that meets a triangle at least μ inside its other edges is covered, where μ is the snapping error in world units at the occluder (1/256 pixel). Z-fighting is outside the claim, because dropping the cluster behind can only remove bleed-through.
- **E7. Other PVS consumers.** Server entity transmission and sound read the same rows. An entity in B is invisible from A if B's volume is, so the geometric claim covers entities too.

### 1.2 The point sets

- **Camera points P_A.** Every point of the closure of A's non-solid leaves. A noclip or scripted camera can be anywhere in a leaf, and a point on a leaf plane belongs to one leaf by the tree descent, so closures cover it.
- **Target points Q_B.** Every point of the closure of B's non-solid leaves. Not only the faces listed there: entities, props, particles and decals move anywhere inside B's volume. A face listed in B and also in another leaf is drawn through the other leaf anyway, so the claim only needs B's own volume.

### 1.3 The claims

**Pair claim (absolute).** For a pair (A, B) removed from both rows, every segment pq with p in P_A and q in Q_B satisfies one of the following:

- (i) It passes through the interior of a solid leaf. This is assumption S: solid is opaque. Stock vvis rests on the same assumption.
- (ii) Going p to q, it meets the winding-front of a drawn opaque triangle that is drawn whenever the camera is in A. Going q to p, it meets the front of one that is drawn whenever the camera is in B.

"Both ways" is per segment and is required. `CompressAndCrosscheckClusterVis` (`vvis.cpp:293`) removes the pair from both rows when either row lacks it, so each endpoint is a camera.

**Window claim (relative).** For each window triple the flow dropped (cluster c, windows S, W, T; `Occluders_Block`, `occluders.cpp:2513`), every line that meets conv S, conv W and conv T in that order has, on its piece between S and T, the two front crossings of (ii).

**From the window claim to the pair claim** you need two more facts:

- **F (base-flow soundness).** Every air segment from A to B is carried by the windows of the flow along the leaf chain it traverses. Without occluders this is the default flow's own claim, and it is not proven (section 3.2).
- **The drawn-ness lemma.** The witness triangles are drawn when the camera is at either end. A proof sketch is in section 6. It needs F, a certificate on every drop, and assumption L about leaf-face lists.

Given F, removing a window kills exactly the lines through it. That holds for the default flow, where each chain is independent. It holds for the merge flow, whose merged windows are supersets of their inputs. And it holds for the might-see pruning with an occluder-reduced `portalvis`: a line blocked both ways on its sub-piece p..X is blocked both ways on the larger piece base..X, so the pruning never removes a line that the base portal's flow needs.

## 2. Every decision that drops a window or a pair

Arithmetic in `occluders.cpp`:

- double throughout, `float_control(precise)` and `fp_contract(off)` (`:146-147`);
- inputs are float32 BSP data (exact in double) and the flow's double windows;
- the displacement vertices are built in float32, step by step as the engine builds them (`:1140-1191`).

Classes:

- (a) provable as written;
- (b) provable after the named change;
- (c) not provable in its present form, with the counterexample shape.

Pre-filters that can only keep a window (they make the test return "not blocked") need no proof: `UseBoxMeets` (`:2541`, `:2571`), the cluster lists (`:2138-2178`, `:2450-2471`), `portalsReach` (`:2431-2448`), the group bounds pre-check (`:1650-1652`), the `len < 1` and gap checks (`:1735`, `:1748`). They are listed only where a later step relies on them.

### 2.1 Where a drop takes effect (outside occluders.cpp)

| # | Where | Decision | Claim it rests on | Class |
|---|---|---|---|---|
| F1 | `flow.cpp:868-874` | `Occluders_Block` true: T is neither marked in `portalvis` nor flowed through | Every line through S, W, T is blocked on its S..T piece (the window claim), and the S..T piece lies inside every camera-to-target segment that follows this chain (S is on A's base portal, T before B) | (a) given the window claim |
| F2 | `mergeflow.cpp:872`, `:898` | the same on merged states; on the first hop W = S | Merged windows are convex hulls of what arrived (supersets), so the lines through the original chain are among those tested | (a) |
| F3 | `vvis.cpp:293` | the pair is removed from both rows when either row lacks it | Needs every segment to be blocked both ways; the both-ways rule supplies exactly that | (a) |
| F4 | `flow.cpp:118-207` (ChopWinding), `:229-354` (ClipToSeperators), `mergeflow.cpp:62-63` | the base flow's windows | **Not a superset of the exact clip.** A vertex classified ON while it lies up to 0.01 in front of the plane, followed by a BACK vertex, gets no split point on that edge (`:167-179`). A sliver of the kept side up to 0.01 thick is lost. The separator acceptance (`:309-324`) also accepts pass points up to 0.01 on the wrong side. | (c) for the pair claim; (b) after a conservative chop (section 3.2) |

### 2.2 Planar test (forward with A=S, M=W, B=T; reverse with A=T, M=W, B=S)

| # | Where | Decision | Exact claim | Arithmetic and margins | Class |
|---|---|---|---|---|---|
| P1 | `:2043-2108` | which faces are occluders | A world face, listed in a non-solid leaf with a cluster (`:2030-2040`), opaque by `s_MatRules` (`:492-526`), every vertex within `EPS_SLAB_MAX` 0.5 of its plane (`:2073-2077`), every **fan** triangle clockwise from the front (`:2078-2090`) | float inputs, double dot products | Materials (c): engine behaviour, assumption M. The fan rule is (c) as a premise: **it does not check the triangles the engine draws** for faces with a primitive (measured in section 3.1). The conclusion survives through the winding-number argument, (b) |
| P2 | `:937-1042` | which faces form one surface (a component) | Two faces join only along an edge with bit-identical endpoints in opposite directions; every other edge is outline | exact `==` on doubles from floats (`:951-968`) | (a) for the gluing. The slab middle plane and delta (`:1037-1040`) carry rounding of about 1e-12, padded by 1e-6 (`SlabDelta`, `:776`): (b), a stated rounding bound |
| P3 | `:1391-1395` | S (and W) strictly in front of the slab, T strictly behind | All vertices beyond `EPS_SIDE + delta` (0.05 + delta), so the convex windows are beyond | double; margin 0.05 against roughly 1e-11 of error | (b) trivially (interval arithmetic decides it) |
| P4 | `:1343-1365`, `:1327-1339` | C = projection of conv(A ∪ B) ∩ slab, as the hull of the crossings of every vertex pair with the two slab planes | Exact in exact arithmetic: the edges of conv(A ∪ B) that cross the slab join an A vertex to a B vertex, and no vertex lies inside the slab | constructed points, double, about 1e-12 off. `Hull2`'s pre-filter (`:263-287`) drops only points strictly inside the extreme quadrilateral by 1e-7·ext² (degenerate quadrilaterals keep everything) | (b): the computed C is within 1e-11 of the true one; the 0.1 outline margin absorbs it. V1 checks it outright |
| P5 | `:1411-1419` | C ∩= cross(M, B) (forward) or cross(A, M) (reverse) when M is strictly on its side | Lines through A, M, B in order cross the slab between M and B | as P4 | (b) |
| P6 | `:1427-1432`, `:2193-2228` | C ∩= the leaf polygon when the cluster is one leaf and (M is on its side, or M is A or B) | The W..T piece lies in the convex leaf L, so its slab passage projects into proj(L ∩ slab). That set is a subset of the polygon of the bounding lines moved out by delta·abs(n_leaf · n) (correct, checked) | double; leaf planes from the tree path (`:1053-1080`) | (a) for lines inside L. The windows come from the `.prt`, whose coordinates VBSP snaps to integers within 0.001 or prints with `%f` (`vbsp/prtfile.cpp:34-40`), so W and T can poke about 0.001 outside L. Lines that leave L there are not this chain's business under F. State this in the claim |
| P7 | `:1437` | C with fewer than 3 vertices, or area under 1e-6, keeps the window | keep-only | | n/a |
| P8 | `:1467-1470` | bounds pre-check, slack `EPS_BOUNDS` 0.002 only with the leaf clip | keep-only in effect: the outline test decides coverage. The slack can only admit a C that P9 then has to clear | | (a), as the doc argues |
| P9 | `:1473-1489`, `SegHitsGrown` `:342-372` | no counted outline edge within `EPS_COVER` (0.1) of C | C does not meet the projected outline | Liang-Barsky against edges pushed out by 0.1 (a superset); double | (b) |
| P10 | `:2229-2253` | an outline edge on or outside a leaf bounding line, with the component on the leaf's side, is **skipped**, with **no tolerance** | C lies inside the leaf polygon and so cannot meet an edge on or outside its boundary | exact only for axial planes with integer vertices and delta 0 (checked: the basis, the leaf-line coefficients and the 2D points are then exact). Elsewhere a rounding flip of order 1e-12 can skip an edge that lies 1e-12 inside the leaf | Geometric claim (a) in exact arithmetic, **(b) with exact predicates** (the test is the sign of a polynomial in float and double inputs). At pixel level, **(c) when the leaf plane is a portal and not solid-backed**: a ray within μ of the face edge may miss the triangle under snapping and run on through T into the dropped cluster (a void "sparkle"), where the base flow would have drawn B. Behind a solid-backed plane, the ray hits that wall's own drawn face. Change: skip only edges whose far side is solid, proven by descending the BSP with a thin prism beyond the edge |
| P11 | `:1491-1503` | the centroid of C lies in some face polygon of the component (`PointInConvex` with slack 1e-7 on the unsafe side) | C crosses no outline, is connected, and has one point inside, so all of C is inside | the slack is safe only because of P9's 0.1 margin. Non-convex face polygons (measured: faces with duplicate vertices and spurs, section 3.1) make `PointInConvex` meaningless, though in the safe direction | (b): replace with an exact winding number of the projected outline around one point of C (section 4.3) |
| P12 | `:1-125` (proof text), `:2079-2090` | "the drawn surface is a graph over the polygon, no fold" | Premise **false** for 47 measured faces on two maps (section 3.1): their primitives contain clockwise and counter-clockwise triangles | | (c) as an argument. The conclusion is (b) by the winding-number argument: whatever the triangulation, if the 2-chain of drawn triangles has the face cycle as its boundary, the signed number of crossings of a line passing through the slab inside the outline is the winding number (+1), so at least one crossing is from a front |
| P13 | `:2536-2592` | blocked when one forward component and one reverse component both prove | both ways, per line (S..T piece) | | (a) |
| P14 | drawn-ness (implicit) | the witness face is drawn when the camera is at either end | The component is listed for cluster c because **one of its faces** is listed in c's leaves (`:2138-2151`), not necessarily the face that the crossing hits | | (b): the drawn-ness lemma under F and L (section 6), or the stricter rule that V1 builds components only from faces listed in c's leaves |

### 2.3 Heightfield test

| # | Where | Decision | Exact claim | Arithmetic | Class |
|---|---|---|---|---|---|
| H1 | `:1088-1228` | which displacements are surfaces | flat cell clockwise along the base normal (`:1211-1213`). Every cell strictly convex and turning the same way with margin `2·EPS_LATERAL·(e1+e2) + 4·EPS_LATERAL² + EPS_CELL` (`:1214-1226`), so every triangle of either diagonal faces up in projection, even if the engine's vertices sit up to 0.01 aside | float32 model and double turn tests; margin at least 0.02 against about 1e-9 of error | (b) given D. D (the engine's vertices equal the model within `EPS_LATERAL`) is an engine assumption: it holds if the engine's compiled `GenerateDispSurf` performs the same float32 operations (SSE, no FMA contraction, no reassociation under the engine's own `/fp` flags). Not provable from the BSP |
| H2 | `:2362-2400` | sewing: members are one surface only where every vertex of the shared edge is bit-identical in the model | the triangle chain cancels exactly there | exact `==` | (a) for the model; **depends on D at bit level**: if the engine reassociates differently for two members, a crack of an ulp appears where the model says the edge is sewn. Pixel-level only, and the in-game test in section 7 would catch it |
| H3 | `:2404-2415` | members whose base quads overlap are not grouped | keep-only | | n/a |
| H4 | `:1658-1667` | no group outline edge within 0.1 of P = hull of the projected S ∪ T | the projection of conv(S ∪ T) crosses no outline | double; margin 0.1 | (b) |
| H5 | `:1679-1701` | the centre of P lies over a cell (slack 1e-7) | with H4, every point of P is over at least one layer | the slack is safe because of H4's margin | (b) |
| H6 | `:1709`, `:1715`, `SideOfSurface` `:1575-1626`, `ClipOverQuad` `:1516-1542` | S and T above every layer over them by `EPS_H` 0.1, with each layer bounded per cell by its highest corner and cells grown by `EPS_GROW` | n = 0 at S and T | height is linear on the clipped convex polygon, so checking vertices is enough. Grown cells and grown boxes are conservative | (b) |
| H7 | `:1733-1773` | cutting planes Q contain "up", between S and T (strictly, by `4·EPS_SIDE`) | S behind Q and T in front, so every segment crosses Q once inside conv(S ∪ T) ∩ Q | | (a) |
| H8 | `:1776-1813` | conv(S ∪ T) ∩ Q is under every layer over it by 0.1 | n ≥ 1 on that slice, so every segment goes from n=0 to n≥1 and back to 0. It crosses a layer downward (from its front) and one upward (seen from the T end, from its front) | hull of the vertex-pair crossings; the 3D points are recovered by exact matching (correct because `Hull2` keeps copies) | (b) |
| H9 | `:2609-2615` | the test is also tried with W in place of S | W..T is a sub-piece of S..T | | (a) |
| H10 | drawn-ness | the displacement is drawn | The engine links by bounds (E3), a superset | | (b) as P14 |

### 2.4 What makes "proven" impossible as written: the (c) items in one list

1. **Material opacity (P1)** is engine behaviour. It is decided by tables, not geometry. It stays assumption M.
2. **The base flow's chop (F4)**. Counterexample shape: a line through a chain grazes within 0.01 of a separating plane built from a source edge and a pass vertex, at a target window where one vertex is ON on the front side and its neighbour is BACK. That line is not carried. Without occluders the pair survives on other, slack chains. With occluders, those chains are cut (correctly, their lines are blocked), the pair drops, and the real line is a hole. This is not a bug in the occluder test, but `-occluders` exposes it.
3. **Zero-tolerance skip on a portal plane (P10)**, at pixel level. Counterexample shape: a detail face whose edge lies exactly on a VBSP split plane (a block-grid plane at a multiple of 1024 is the likely case), with air beyond. Rays within μ of that edge can show the void.
4. **The no-fold premise (P12)** is false for primitive-drawn faces. The fix is a better argument, not different output.
5. **Near-plane clipping.** Not in occluders.cpp at all. A camera closer than the near plane to an occluder sees through it. Counterexample shape: a noclip camera pressed against a detail wall that closes a hall. The base flow draws the room behind, and `-occluders` leaves a void. Players cannot get that close if the occluder is player-solid (the hull is at least 16 units against a near plane of a few units). This is the same class of artifact as noclipping into a structural wall in stock Source. It can only be excluded by restricting occluders to player-solid brushes, which is not done.
6. **`vvis_chain_line.py` as a proof tool.** Its "exit 1, ruled out" rests on HiGHS float LPs. A cell ruled out by `t < 0` from a float LP is not proven. It becomes (b) when the LP's Farkas dual is checked in rationals and the Lipschitz bound is computed in outward-rounded interval arithmetic. This matters because `docs/vvis_mergeflow.md` leans on it.

## 3. Findings from this study

### 3.1 Faces drawn by a primitive: the fan check does not see them (measured)

`prim_check.py` and `prim_check2.py` read the BSP primitives (lumps 37 and 39) for every world face that some non-solid leaf with a cluster lists. Both are read-only and reuse the checker's `Bsp` reader.

| Map (BSP used) | Such faces | With a primitive | Primitive triangles clockwise / counter-clockwise / zero | Primitives whose triangle-chain boundary is exactly the face cycle | Faces with a counter-clockwise primitive triangle that **pass vvis's fan check** | Largest counter-clockwise triangle |
|---|---|---|---|---|---|---|
| d1_trainstation_03 (`tests/out/issue97`) | 4,870 | 220 | 2,042 / 0 / 4 | 220 of 220 | 0 | - |
| d2_coast_11 (`tests/out/issue177/coast_vis`) | 3,792 | 187 | 1,337 / 11 / 54 | 187 of 187 | 4 (faces 788, 799, 803, 1176; CONCRETEWALL047C, METALWALL017A) | 23.6 units² |
| d1_trainstation_02_hrcs (`tests/maps/...7ba6f1ac2eb2.bsp`) | 26,713 | 214 | 1,188 / 51 / 104 | 214 of 214 | 43 (e.g. faces 855, 856, 875, 876, metalroof006a) | 4.9 units² |
| fightspace3_unittest (`tests/out/bspwalk/fightspace3_measure`) | 34,225 | 0 | - | - | - | - |

Face 788 on the coast is typical:

- Its cycle is 0, 1, 2, 3, 4, where vertex 3 is bit-identical to vertex 0 and vertex 4 is 0.2 units from it (a VBSP weld).
- The fan passes: one clockwise triangle and two of zero area.
- The primitive draws (0,1,2), plus (0,2,4) and (2,3,4). The last two are the same sliver with opposite windings, lying just outside the main triangle's edge 0-2.

So the engine draws a two-sided sliver past the face's outline. That only adds cover. But "the drawn surface is a fold-free graph over the polygon", the premise of the planar proof (`occluders.cpp:64-76`, doc "Planar proof"), does not describe these faces.

The conclusion still holds, because every primitive's triangle chain has the face cycle as its boundary (all 621 checked). The signed crossing count of a line through the slab, over a point where the outline's winding number is 1, is then 1, whatever the triangulation, folds included. That is the argument V1 should check (section 4.3), and the one the header comment should state.

Whether these BSPs are byte-identical to the ones measured in the doc was not checked. They are the copies in the tree.

### 3.2 The base flow is not a superset of the exact clip

This is from reading `ChopWinding` (`flow.cpp:118-207`).

- Points with |d| ≤ 0.01 are ON and kept.
- An ON vertex followed by a BACK vertex gets no split point on that edge.
- When the ON vertex lies on the front side (0 < d ≤ 0.01), the triangle between it, the true crossing on the ON-BACK edge, and the next split point lies on the kept side, and it is dropped.

That triangle is at most 0.01 thick. The separator acceptance (`:309-324`) also accepts pass points up to 0.01 on the source's side.

So F is false at the 0.01 level in both flows (the merge flow has `VIS_EPS` 0.01 and `CONTAIN_EPS` 1e-6, `mergeflow.cpp:62-63`).

A conservative chop is a small change:

- clip against the plane moved 0.01 outward, with the same ON/BACK logic relative to the moved plane, so the result contains the exact half-space clip whenever rounding is far below 0.01;
- accept a separator only when no pass point lies on the source's side of it (an exact sign test with no tolerance), with the source strictly behind.

It makes the base flow's window containment provable. It changes the default flow's output: a few pairs would be gained, and byte identity with today's lump would be lost. That is the owner's call. It is the only route to an absolute claim that does not go through V2.

### 3.3 Drawn-ness was not argued anywhere

The header and doc prove "the line meets O from its front". They never prove that O is drawn when the camera is in A or in B. Section 6 gives the lemma. It holds under F, a certificate on every drop, and L. L is VBSP listing a detail face in every leaf its fragments reach. `vbsp/detail.cpp:113` classifies with an epsilon of 0.001, so a fragment at most 0.001 thick inside a leaf is not listed there. That is a residual gap of 0.001, which V1 closes by building components only from faces listed in the current cluster's leaves.

### 3.4 OCC_VERIFY

`OCC_VERIFY` (`:1825-1943`) samples 1,000 segments per displacement drop. Its own comment says it "checks the proof, not the model". It is superseded by V1, which checks every planar and heightfield drop exactly.

## 4. V1: an inline certificate checker in vvis (always on with `-occluders`)

### 4.1 What it is

A new translation unit, `src/utils/vvis/occluder_proof.cpp`, that shares nothing with `occluders.cpp` except the material verdicts and the BSP arrays.

- `Occluders_Block` keeps its fast path.
- On the rare "blocked" outcome (0.1% to 1% of tests), it hands the checker a witness:
  - planar: forward component id, reverse component id, and which windows (S or W) and whether the leaf clip applied;
  - heightfield: group id, S or W, and the offset of the plane Q that worked.
- The window is dropped only if the checker proves the witness. Otherwise it is kept and a refusal counter goes up. It should read 0 on every map; anything else is a fast-path bug or a near-degenerate case to look at.
- No state crosses threads, so the PVS is still the same at any thread count.

### 4.2 What it proves

For the window triple (cluster c, S, W, T), with the line set ℒ being the lines meeting conv S, conv W and conv T in that order (restricted to those inside leaf L when c is one leaf and the leaf clip is used), every line in ℒ has two crossings on its S..T piece:

- one going S to T, from the front of a triangle that the engine draws (by E5) for a face listed in a leaf of c and classified opaque;
- one going T to S, likewise.

For heightfields the triangles are those of the displacement model, under D.

That is the window claim of section 1.3, with drawn-ness tied to cluster c.

### 4.3 The planar certificate (one direction)

1. **Σ** = the triangles the engine draws for the witness component's faces: the fan, or the primitive's triangle list (read from lumps 37 and 39, not assumed). V1 keeps only faces listed in a leaf of c, which is the drawn-ness tightening.
2. **∂Σ** = the triangle edges that do not cancel: same endpoints, bit-identical, opposite directions, counted with multiplicity. This replaces the outline from face polygons. It handles primitives, folds, duplicate vertices and spurs without special cases.
3. **The slab.** [lo, hi] = the outward-rounded range of n·v over Σ's vertices, with n the float plane normal of the planenum. All of Σ lies in it by convexity, and no flatness cap is needed for soundness.
4. **Sides.** Every vertex of A (and of M when M is used) has n·x > hi, and every vertex of B has n·x < lo. These are interval tests; 0.05 is the fast path's margin, not the proof's.
5. **The passage region.** Let K = conv(A ∪ B) ∩ slab, intersected with conv(M ∪ B) ∩ slab when M is used, and with L when the leaf clip is used. Its projection along any fixed k with k·n > 0 (V1 uses the exact projection given by the double basis u, v, whose kernel is transverse to n) must not meet the projection of any counted edge of ∂Σ. Counted means all of them, except edges that are proven solid-backed (the P10 change). Implementation: the fast path's C is passed as a hint polygon H with double vertices, grown by 0.05. V1 checks, with intervals, that every vertex-pair crossing point lies strictly inside H (or that the clip polygon does, for the leaf case), and that H misses every counted projected edge. Those are orientation predicates on doubles; decide them with intervals and fall back to an exact expansion `orient2d` when an interval contains 0.
6. **Winding.** The winding number of the projected ∂Σ around one vertex of H's interior is +1 or more. This is an exact ray-crossing count with exact `orient2d` and the half-open rule.
7. **The conclusion, per line.** Move its passage within the convex projected K to a passage along k through that point; ∂Σ is never met. Its signed intersection number with Σ equals the winding number, which is at least 1. So it meets at least one triangle from its winding-front.

This drops three premises the current proof needs: the fan rule, the flatness cap (`EPS_SLAB_MAX` stays only as a cost limit), and the convex-face centroid test. It adds the primitive read. Steps 5 and 6 are the only ones with geometry in them, and both are sign tests.

### 4.4 The heightfield certificate

The heightfield certificate is the same argument as H1 to H9, re-run in interval arithmetic:

- cell convexity and orientation, re-checked exactly on the projected model vertices for the cells the check touches (cached per group);
- the group's ∂Σ by edge cancellation over the model triangles with CCoreDispInfo's diagonal pattern, which replaces the per-member grid-edge outline;
- P versus ∂Σ, the centre over a cell, S and T above by `EPS_H`, and the slice at the named Q under by `EPS_H`.

Every predicate has a margin of at least 0.02, so intervals decide all of them, and a refusal means a real near-degeneracy.

### 4.5 The skip rule's exact predicate (P10)

The one zero-margin predicate is "outline edge e lies on or outside leaf plane h, and the region beyond it is solid". It needs exact arithmetic.

- For axial planes with integer coordinates the double computation already is exact, and V1 detects this cheaply (all inputs integers, plane axial) and accepts it.
- Otherwise V1 evaluates the sign with expansion arithmetic on the float and double inputs, and requires the far side to be solid: the slab prism beyond e, over the part of H past e, descends the BSP entirely into solid leaves, using interval classification against node planes, splitting where needed, and refusing when unclear.

An edge on a portal plane with air beyond is counted with the normal margin. That costs drops wherever a detail edge sits exactly on a split plane. Measure it (section 8).

### 4.6 Cost (estimate; the per-check microseconds are not measured)

Planar check: about 160 crossing points (9 × 9 window vertices × 2 slab planes) tested against a hint polygon of about 8 edges, in intervals, plus the counted-edge tests near H and a winding count. Estimate 20-60 µs per direction, and both directions are checked. Heightfield: about the cost of one `HeightfieldBlocks` call in intervals, about 3-5x the double call, estimate 0.2-1 ms.

The counts are the drops in `docs/vvis_occluders.md`; the flow times are its tables.

| Map, flow | Drops by faces / displacements | V1 CPU s (estimate) | Flow with `-occluders` | Share |
|---|---|---|---|---|
| d1_trainstation_02_hrcs exact | 602,484 / 0 | 25-70 | 115.7 s wall × 32 threads, about 3,700 CPU s | under 2% |
| d1_trainstation_02_hrcs merge | 34,686 / 0 | 1.5-4 | 6.0 s wall | 1% to 2% |
| d1_trainstation_03 exact / merge | 2,673 / 696 (faces) | under 0.3 | 8.7 / 1.5 s | about 0 |
| d2_coast_11 merge | 17,412 / 23 | 1-2 | 7.2 s (17 s after item 1) | under 1% |
| fightspace3_unittest merge | 1,595,720 / 37,250 | 70-190 (2-6 s wall on 32 threads) | 566 s | under 1% |

The forward proofs that find no reverse half (95% on d1_trainstation_03) drop nothing and are not checked.

## 5. V2: an independent pair prover (suite gate; optional post-pass)

### 5.1 What it proves

The pair claim of section 1.3 for every pair that the `-occluders` run removes and the run without it keeps. It is independent of the flow and of F, and it checks drawn-ness directly against the final rows.

It shares with vvis only the BSP and the published displacement construction. The material table is the checker's own; `vvis_occluder_check.py`'s `Materials` and `Bsp` are reused, and its `--disable-rule` mutation suite keeps covering them.

### 5.2 Reduction to portal pairs

Every segment from p in A to q in B either passes through solid (blocked by S) or has a last exit point s from A's closure and a first entry point t into B after it. Then s lies on a portal of A, t on a portal of B, and the piece s..t lies in the segment pq. So it is enough to prove that for every portal pair (P_a of A, P_b of B) and every (s, t) in P_a × P_b, the segment s..t is blocked both ways.

The portals are taken from the BSP, not the `.prt`, which is snapped within 0.001 (section 2.2, P6). They are the boundary facets of A's leaves (from the tree path's half-spaces) that are not solid-backed, computed with exact predicates. Equivalently, use the `.prt` windings grown by 0.002 and prove each grown winding covers the exact facet.

Blockers inside A or B are never used, because the camera can stand on either side of them. vvis uses none either: its blockers lie between S and T.

### 5.3 Branch and bound over (s, t) cells

The domain per portal pair is P_a × P_b (4-D). A cell is a pair (σ, τ) of convex sub-polygons. A cell is closed by any one of these certificates:

- **Solid.** A plane H with σ strictly on one side and τ on the other, such that the slice of the shaft conv(σ ∪ τ) by H descends the BSP entirely into solid leaves. Classify the slice polygon against each node plane with intervals; split it where it straddles; refuse when unclear. Both ways, by S.
- **Planar, fused with solid.** Forward: a component O (front toward σ) with the V1 conditions on the shaft. Counted ∂Σ edges are only those whose far side is not proven solid by the prism descent of 4.5. This fusion is what lets a detail wall flush against structural walls close a cell: without it, cells straddling the junction never close at any depth. Reverse: another component, or solid. Per line, blocked = solid at H1, or (front crossing at O1 and (solid at H2 or front crossing at O2)).
- **Heightfield.** V1's certificate on (σ, τ).
- **Empty.** σ × τ has no segment in air at all. This is a special case of solid.

Cells that no certificate closes are split: σ or τ, whichever is larger, into 4.

When every cell of every portal pair is closed, V2 checks drawn-ness:

- every face used as a forward witness has a listing leaf whose cluster is in A's final row;
- every reverse witness has a listing leaf in B's row;
- for displacements, a leaf it touches (E3).

Proof outcomes:

- **Proven.**
- **Not proven:** a cell budget was exhausted, or a witness is not drawn. Report the cell (an s..t segment at its centre and the smallest margin found), like `vvis_chain_line.py`'s exit 3.

The budget is counted in cells, not seconds, so the outcome is deterministic.

The arithmetic follows V1's: intervals with exact `orient2d` and `orient3d` fallbacks. No floating-point LP is in the trust path. If an LP is used to find witnesses (for example a separating plane H), its result is a hint that the certificate tests above re-check.

### 5.4 Termination: when it finishes, and when it cannot

It finishes on every pair whose blocking has a positive margin in line space. Every line then has a neighbourhood closed by one fused certificate, and cells shrink until they fit. The cell count near a critical 3-D set of lines is roughly (L/m)³ for portal size L and margin m. That is adaptive, so only near critical sets.

It never finishes where blocking switches between two blockers that do not fuse, with no overlap: two detail faces of different components meeting at an edge that is not shared exactly, or a face edge meeting a displacement. The cells straddling the switch never close. V1 refuses the same configurations (the outline margin), so on pairs that vvis dropped with certified windows this should be rare. But a pair can be dropped through many windows whose union of blocked lines covers the pair only with zero overlap. That case is exactly what V2 is for, and it reports it.

### 5.5 Inner engine: two designs

1. **4-D cells (above).** Simple: each certificate is V1's code on a shaft. Cost is the 4-D cell count.
2. **2-D cells over s, with an exact from-region umbra on P_b's plane.** For each σ, compute on P_b's plane:
   - the solid umbra (the intersection over σ's vertices of the shadows of each solid slab polygon; correct for convex blockers);
   - U_fwd and U_rev = P_b minus the penumbrae of the counted ∂Σ edges (the penumbra of a segment from a convex source is the convex hull of the projections of its endpoints from σ's vertices), each restricted to the inside components.

   Then require P_b ⊆ U_solid ∪ (U_fwd ∩ U_rev) with exact 2-D polygon booleans. The critical sets become 1-D on P_a, so it needs far fewer cells, but each costs 2-D booleans with exact constructions (rational arithmetic, about 100 µs to 1 ms).

Build (1) first in Python on the fixtures, measure, then decide.

### 5.6 Cost

Not established. A model only:

| Map | Pairs to prove (exact / merge) | Portal pairs per cluster pair | Cells per portal pair | Per cell |
|---|---|---|---|---|
| d1_trainstation_02_hrcs | 86 / 84 | unknown, roughly 10-100 | 1 (a thick wall closes the root) to 1e5 (grazing) | about 1 ms numpy, 10-50 µs C++ |
| d1_trainstation_03 | 32 / 19 | | | |
| d2_coast_11 | 5 (merge) | | | |
| fightspace3_unittest | 2,135 (merge) | | | |

That gives, in C++ with 32 threads: seconds to an hour on the HL2 maps, and minutes to many hours on fightspace3. Python is fine for the fixtures (each is one hall and a handful of pairs), and probably for d1_trainstation_03 (19 pairs), but not for fightspace.

A post-pass in vvis also needs the flow without `-occluders`, to know which pairs the occluders removed. For the merge flow that is 1.3-22.5 s on these maps; for the exact flow, 6.3-46.6 s on the HL2 maps.

The first action is to measure: prototype design (1) in Python on top of `vvis_occluder_check.py`, run it on the fixtures and on d1_trainstation_03 merge (19 pairs), and record cells per portal pair and pairs not proven.

### 5.7 How it runs

- **Suite gate (always).** Replace the sampled check in `run_sightline_tests.py` and in the four-map soundness runs with V2's proof:
  - exit 0 when every removed pair is proven;
  - exit 2 when a pair has a clear segment (found during the search: a cell whose centre segment is clear, which is a real hole);
  - exit 3 when a pair is not proven within the budget.

  Keep the sampled check as the cheap first pass that finds holes fast.
- **Post-pass in vvis (opt-in now; default only after measurement).** `-occluders` then runs:
  1. the flow without occluders (needed to know which pairs the occluders removed);
  2. the flow with occluders and V1;
  3. V2 on the pairs removed, with a per-pair cell budget, restoring both rows' bits for every pair not proven.

  The result is sound by construction for every pair the occluders removed, independent of F and of any bug in either flow's occluder hook. Restoring an unproven pair only gives back tightness, never correctness, which is what "results must not trade quality" asks. The cost is one more base flow plus V2.

## 6. What is proven afterwards, and under which assumptions

### 6.1 With V1 only (inline, always on with the flag)

**Theorem W.** Every window the flow drops satisfies the window claim of section 4.2. This is exact up to the interval-arithmetic implementation, and the drop is refused when unsure. It assumes M, E4, E5, D (heightfields), and nothing about the flow.

**Corollary.** Under F as well, every pair `-occluders` removes, and the base flow keeps, has all its segments geometrically blocked both ways. F is false at the 0.01 level today (section 3.2).

**Drawn-ness lemma.** Given the corollary and L, the first front crossing from p along pq lies on a face listed in the leaf containing it, in a cluster Y. The prefix from p to that crossing is not blocked going forward, so (A, Y) is not "all blocked both ways". The base flow carries the prefix (F), and no drop can remove it (Theorem W: a dropped window's lines are blocked on the S..T piece, which lies before the crossing). The reverse argument puts A in Y's row too. So Y is in A's final row, and the face is drawn. With V1's rule "witness faces listed in a leaf of c" and the crossing inside c's leaf, L is only needed for c's own leaf.

### 6.2 With V1 and V2 as a post-pass

**Theorem P.** Every pair that `-occluders` removes beyond the base flow satisfies the pair claim, with drawn-ness checked against the final rows. Assumptions:

| Id | Assumption | Status |
|---|---|---|
| M | The material rules (`s_MatRules` in vvis and the checker's own table) call opaque only materials the engine draws opaque in every runtime state | Not provable; tested by the `rules` mutation suite and the fixtures |
| S | Solid leaves are opaque: every air-to-solid boundary has a drawn opaque face | The stock vvis assumption; false for nodraw sides facing air, the same in the base flow |
| E1 | Each view uses its own origin's cluster row; a view in solid draws everything | Engine; the water reflection is unverified |
| E2, E3 | Faces are drawn through any visible listing leaf; displacements through any linked leaf | Engine |
| E4 | Back faces are culled by winding (clockwise is the front); `$nocull` draws both sides | Engine |
| E5 | The drawn triangles are the fan, or the primitive (vertCount 0), at the BSP's float positions | Engine; V1 and V2 read the primitives |
| D | Displacement vertices as modelled, within `EPS_LATERAL`, and bit-exact on sewn edges | Engine (compiled float flags); test in section 7 |
| E6 | Shared bit-identical edges are watertight, and coverage holds beyond μ inside an edge. μ is at most `EPS_COVER` (0.1) world units at the occluder when 1/256 of a pixel at the occluder's distance is at most 0.1 units: about 24,000 units at 1920 pixels across a 90 degree view, 48,000 at 3840 | Engine and GPU |
| NP | Cameras are at least the near-plane distance from every occluder they look through | False for noclip and scripted cameras; holds for players at occluders that are player-solid |
| I | Input ranges: coordinates within ±16384 and float32 (exact in double), so the interval error bounds hold (degree-3 determinants up to about 4e13, absolute error about 1e-2 cubic units, against margins of 1e3 or more) | BSP format |
| L | VBSP lists a face in every non-solid leaf where a fragment more than 0.001 thick lies (`vbsp/detail.cpp:113`) | Needed only for V1's corollary, not for V2, which checks drawn-ness directly |

### 6.3 Without V2: what default-on would honestly promise

Every drop is certified against the flow's windows, under F, which holds up to 0.01. Say exactly that in the docs, not "proven".

## 7. Tests that fail when an assumption breaks

| Assumption | Test | What breaks it |
|---|---|---|
| E5 (primitives) | BSP script (extend `prim_check.py` into the suite): every face with a primitive has type TRILIST, vertCount 0, indices inside the face, and a triangle-chain boundary equal to the face cycle. Today 621 of 621 pass on three maps | A VBSP change to the T-junction primitives (`faces.cpp:1401-1486`); a strip primitive, or one with its own vertices |
| V1 refusals | Every suite run and every map run prints V1's refusal count; the suite requires 0 on the fixtures | A fast-path bug (it would otherwise drop a window it cannot prove) |
| M | The existing `rules` case (43 rules, 46 variants), `--expect-material` | A material rule deleted or mis-read in either table |
| D, E6 | An in-game render probe (as `proplm_ingame_check.py` does on SDK 2013 MP): `valley_disp_sewn` and `hall_detail_wall` compiled **without** `-occluders`, with a brightly lit room behind, screenshots grazing along the seams and the wall's edges at several angles and distances. Any pixel of the room behind is a crack the proof assumed away | Engine displacement float differences, T-junction cracks, rasterization gaps |
| NP | Same probe with the camera moved to 1, 4 and 8 units from the occluder (noclip): documents the distance at which the room behind shows through, which pins r_nearz | Shows where NP fails; it does not make NP true |
| E1 (view in solid, water reflection) | In-game: noclip into a solid brush with `-occluders` on a fixture and check that the far room is drawn; a water fixture with the reflected view looking into a removed cluster | Engine behaviour different from what is assumed |
| L | BSP script: for every world face, clip it against the tree (exact) and list the leaves holding a fragment more than 0.001 thick; each must list the face | A VBSP change to `FilterFacesIntoTree` |
| F (if the conservative chop is built) | A synthetic chain (`make_corridor_prt.py`) with a line exactly ε off a separator: the pair must stay | Someone restoring the stock chop |
| V2 itself | Mutants: the solid-fusion rule removed (`hall_detail_flush` must become "not proven"); one-way planar (`hall_card_oneside`: a clear segment is found); drawn-ness check removed, against a fixture whose witness face is listed only in a leaf outside A's row (new fixture: a `$nocull` card coplanar with a split plane) | V2 regressions |

## 8. Proposed changes, in order

1. **Header comment and doc.**
   - Replace the "graph over the polygon, no fold" argument with the winding-number argument.
   - State the primitive finding (section 3.1).
   - State drawn-ness and assumption L.
   - Say in the doc that the claim is relative to the flow's windows (F).

   Docs only.
2. **V1** (`occluder_proof.cpp`, new; `Occluders_Block` hands it the witness).
   - Read the primitives.
   - Build ∂Σ by triangle-edge cancellation.
   - Use intervals plus exact `orient2d` and `orient3d` (Shewchuk expansions; a header-only rational is the fallback).
   - Add a refusal counter to the report line.
   - Remove `OCC_VERIFY`.

   Acceptance check: the four maps' visibility lumps unchanged (V1 refusing nothing means byte-identical), `run_suites.sh --only vvis_sightline,vvis_mergeflow` passing, refusals 0. A refusal on a map is information to look at, not a failure to tune away.
3. **The P10 skip:** only for solid-backed edges, decided exactly. Measure the pairs removed before and after on the four maps (`vvis_pvs_compare.py`). The fixture `hall_detail_flush` must still be removed.
4. **Components per cluster from faces listed in that cluster's leaves** (drawn-ness without L). Measure as in step 3. If it costs pairs, keep L instead and add L's BSP test.
5. **V2 prototype** in Python on top of `vvis_occluder_check.py`, design 5.5(1).
   - Gate it on the fixtures.
   - Measure cells and time on d1_trainstation_03 merge, then decide whether to write it in C++ and whether it runs inside vvis.
   - Add Farkas-certificate checking to `vvis_chain_line.py` while touching that code, because `docs/vvis_mergeflow.md` cites it as a proof.
6. **The conservative chop (section 3.2):** only if the owner wants an absolute claim without V2. It changes the default flow's output.
7. **Default-on:** only after 2 and 5 (and, for "proven", the V2 post-pass or 6), with an opt-out flag. The suite's plain-flow cases then pass the opt-out explicitly.

## 9. What I could not establish

- **V2's cost**, beyond a range of three orders of magnitude. No prototype was run. Whether d1_trainstation_02's 86 pairs or fightspace's 2,135 finish within a usable cell budget is unknown, as is how many would come out "not proven".
- **V1's per-check cost.** The microseconds in 4.6 are estimates from operation counts, not measured.
- **Engine facts:**
  - whether the engine's displacement vertices are bit-identical to the float32 model (its compiled `/fp` and SIMD flags);
  - what a view origin in solid draws;
  - which row the water reflection view uses;
  - r_nearz's value (not in this repository);
  - the snapping precision of target GPUs.
- **The BSPs.** Whether the BSPs measured in 3.1 are the same files the doc's tables came from (they are copies in `tests/`). Fightspace's copy has no primitives at all, which may be a VBSP difference between builds.
- **The VBSP primitive builder.** I did not read whether it can ever emit a primitive whose chain boundary differs from the face cycle. All 621 measured do not. The test in section 7 pins it.
- **The `.prt` windings.** How far the `.prt` windings deviate from the exact BSP leaf facets beyond the 0.001 snap (VBSP's own portal clipping epsilon was not traced).
- **Line-transversal connectivity.** Whether the set of lines through S, W, T in order can be disconnected. The certificates in 4.3 and 4.4 are per line and do not need it. A "one witness per window" design that leaned on connectivity would.
