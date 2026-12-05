# From sampled to proven: soundness of `vvis_optix -occluders` (#192, design)

Scope: `src/utils/vvis/occluders.cpp` at master 51d0de9b, the two flows that call it (`flow.cpp`, `mergeflow.cpp`), `docs/vvis_occluders.md`, `docs/vvis_mergeflow.md`, `.agents/scripts/vvis_occluder_check.py`. Nothing was built or run against the maps; the only experiment is `xs_err.py` beside this file (rounding of the cross-section arithmetic against exact rationals).

## 0. Bottom line

1. **The planar face test can be proven.** Its geometric argument is sound, and a cleaner proof than the one in the header (a degree / intersection-number argument, section 3) shows it does not even depend on how the engine triangulates a face. Its floating-point margins are 10^3 to 10^9 times larger than the worst rounding. But the code as written is not *conservative by construction* in three places: the convex sets that must contain the sight lines are rounded both ways (and intersected, which can lose a spike longer than `EPS_COVER`), the flush-wall skip is an exact `<= 0.0` on rounded lines, and the fan-orientation signs are not exact. All three are small, local fixes with no measurable cost.
2. **The occluder test cannot be proven on top of today's flow, and this is the blocker.** Every proof in `occluders.cpp` starts from "the flow's windows contain every crossing of a sight line" (header lines 25-30). That premise is false. `ChopWinding` (`flow.cpp:118-197`) and `ClipToSeperators` (`flow.cpp:229-340`, and the copies in `mergeflow.cpp:166-300`) use the stock `ON_VIS_EPSILON` 0.01 band on the unsafe side. The window lost near a separator grows with the lever arm. Without `-occluders` that loss is harmless unless a whole pair hangs on it. With `-occluders` it is not harmless: the occluder test proves that every line *inside the windows* is blocked, then drops the pair, and the visible line the flow had already lost is now the only one left (section 5). The fix is a conservative flow (exact separator checks, outward chops). That changes the default flow's output, so the owner has to approve it.
3. **The material classification cannot be proven at all.** It is a claim about what the engine's shaders draw. It can only be made defensible by turning the blacklist into a whitelist and auditing the whitelist against the SDK shader source. As it stands, the blacklist misses at least `$ignorez`, `$wireframe`, numeric `$flags`/`$flags2` bitfields, `MaterialModify` proxies, and proxies that write `$no_draw` (section 6). Both vvis and the checker miss them, so the checker cannot catch them.
4. **The displacement test can be proven only if the engine builds displacement vertices bit for bit as `BuildDispMember` does.** Sewing (`occluders.cpp:2376-2398`) requires exact equality, and no tolerance can stand in for it: a slit of any width lets a line through. Nothing in this repository establishes bit-exactness. It can be checked in the shipped `engine.dll` (FMA or x87 in `CCoreDispInfo::GenerateDispSurf`), or sewing can be dropped (section 7).
5. **Five engine behaviours must be stated as assumptions.** They are shared with the stock PVS, but the occluders depend on them harder: the near plane (7 units), depth-buffer precision, leaf-list completeness, displacement-to-leaf association, and reflections. Section 2 lists them. Leaf-list completeness can be checked by machine at compile time (proposed); the others cannot.

Recommendation: do not turn `-occluders` on by default until (2), (3) and (4) are closed and (1) is applied. Of these, (1) is a day of work. (2) is the real project: it touches every map's PVS, even with the flag off. (3) and (4) are audits whose outcome may shrink what the flag drops.

## 1. What has to be proven: "visible" for the engine

The engine draws a leaf's faces, displacements and entities when the camera's cluster row has the leaf's cluster bit, the leaf passes area-portal culling and the frustum, and then depth-tests them. vvis can only promise the PVS part, so the claim is about straight segments:

- **Camera set** Cam(A): the closure of the non-solid leaves of cluster A, meaning any point the engine's point-in-leaf lookup can put in A. This includes points inside func_detail brushes, because detail does not split the BSP: a noclip or `point_viewcontrol` camera can sit there.
- **Surface set** Surf(B): the points of world faces listed in a leaf of B, of displacements the engine associates with a leaf of B, and of entities whose leaf list contains a leaf of B.
- A segment [a, b] is **seen from a** if it meets no triangle that is drawn, opaque and faces a (a's side of its winding, or either side under `$nocull`), and does not pass through the interior of a solid leaf.
- **Visible(A, B)** holds if some a in Cam(A) and b in Surf(B) have [a, b] seen from a, or [b, a] seen from b (the camera in B). This is the condition the both-ways rule implements.
- **Stability convention (owner to confirm).** Only an *open set* of such segments counts. A single segment that grazes an edge exactly, a measure-zero set of lines, is not visibility. Rasterization samples pixel centres, so such a line cannot produce a stable pixel unless the mesh has a crack there, and the proofs below treat every crack as open. Without this convention no epsilon-free statement about boundaries is possible.

**Soundness**: Visible(A, B) implies B is in row(A) and A is in row(B) after `CompressAndCrosscheckClusterVis`.

Why the occluder face is drawn when it is needed: the camera at a sees the occluder at the crossing x, which lies in cluster K on the segment. By induction on the number of clusters the segment crosses, (A, K) is kept, because the piece [a, x) is seen from a and is shorter. So K's leaves are drawn. The face at x is drawn **if** it is listed in a leaf of K whose interior the face passes through (assumption E2). This induction is why the PVS's own soundness is needed for shorter chains, and why the flow's soundness (section 5) is part of the occluders' proof.

### Engine assumptions (E), shared with the stock PVS unless marked

| | Assumption | Status |
|---|---|---|
| E1 | A world face whose leaf is drawn is drawn whole, opaque per its material, culled only by the winding of its triangles (`$nocull` aside). | Engine behaviour; not checkable here. Area portals: a closed area portal has a closed door (a drawn brush) in front, which blocks the same lines. Not proven. |
| E2 | VBSP lists every drawn world face in every non-solid leaf whose interior the face's polygon meets. **(occluders only)** | Checkable at compile time (change C7). |
| E3 | The camera is never closer than the near plane (`VIEW_NEARZ` 7 units, per `bw_cubemap.h:41`) to an occluder point it would need. **(occluders: harder than stock)** | False for free cameras. `EPS_SIDE` 0.05 guarantees only 0.05 between a camera and the crossing. The player hull keeps the eye about 8 units from a ceiling and 16 from a wall. A detail wall near-clipped by a spectator camera shows B missing. Stock has the same failure against a thin structural wall. State it; optionally raise the clearance (C12). |
| E4 | Geometry behind an occluder by at least `EPS_SIDE` (planar) or `EPS_H` (displacements) loses the depth test. **(occluders)** | Depth precision at 4,000 units is about 0.14 with a 24-bit buffer and near plane 7, so B's surfaces within 0.05 of a detail wall z-fight through it today. Culling B removes the z-fight. This is a definitional choice ("visible" means geometric), not a proof. |
| E5 | The engine's displacement vertices are bit-identical to `BuildDispMember`'s float32 model (`occluders.cpp:1140-1191`). **(occluders)** | Not established (section 7). |
| E6 | The engine associates a displacement with every leaf whose interior its surface meets. **(occluders)** | Engine code is not in this tree; not established. vvis lists a group for every cluster whose leaf bounds touch it, within plus or minus 1 unit (`:2454-2461`), and that is a superset only if E6 holds. |
| E7 | Water reflections, `point_camera`, the 3D skybox and similar follow straight segments from a camera point in some cluster. | Reflections do not (broken lines). Stock already loses them; the occluders lose more. Outside the claim. |
| E8 | Gameplay uses the PVS too: NPC wake-up (`FindClientInPVS`), networking, sound. | Not a rendering soundness issue, but a default-on flag changes AI behaviour behind detail walls. The owner should know. |

### Input assumptions (A), each with a check

| | Assumption | Check (proposed) |
|---|---|---|
| A1 | Every coordinate (vertices, .prt points, plane dists) satisfies \|x\| <= X_MAX. The error bounds below are stated for X_MAX = 2^15. | Init scans the actual maximum and derives the bounds from it. If it exceeds 2^16, `-occluders` turns off with a message (C1). |
| A2 | A segment from cluster X to Y crosses the shared boundary of their leaves inside the .prt portal winding grown by eps_prt in its plane. | Init computes each cluster boundary from the BSP's own planes (`LeafPlanes`, exact predicates) and measures how far it sticks out of the .prt winding. The flow then grows initial windings by that bound (C10). Unmeasured today. |
| A3 | Arithmetic is IEEE-754 binary64 (float32 in the displacement model), round to nearest, no contraction, no reassociation. | Holds. `occluders.cpp:146-147` (and the flow files) pin `float_control(precise)` and `fp_contract(off)` against the project's `/fp:fast` (`vvis_dll_win64.vcxproj:77`). The x64 build has no `/arch:AVX2`, so MSVC emits no FMA at all. The bounds need a static check that every file in the decision path keeps the pragmas (C1). |
| A4 | Clusters without visclusters are convex: the union of one structural leaf's detail sub-leaves. Visclusters are not convex. | Affects only the flow's chain-completeness argument (section 5). The occluder test already clips to a leaf only for single-leaf clusters (`:2158`). |

## 2. Shape of the proof: only two paths drop anything

Every `return false` and `continue` in `occluders.cpp` keeps the window. So does every filter that leaves a component or group out of a list (`:2168-2178`, `:2431-2448`, `:2454-2461`), and every bounding-box pre-test. Leaving an occluder out can never drop a pair. The proof obligations are therefore exactly the conditions on the two paths that return true, plus the tables those paths read:

- **Planar**: `CoverOneWay` returns true at `:1502` for a forward use, then again for a reverse use, and `Occluders_Block` returns true at `:2585`.
- **Heightfield**: `HeightfieldBlocks` returns true at `:1811`, and `Occluders_Block` returns true at `:2621`, with S or with W in place of S (`:2609-2615`).
- Both are consumed at `flow.cpp:870` and `mergeflow.cpp:872, 898`: T is neither marked nor flowed through.

The one exception, and it matters, is `SideOfSurface`. It returns true when it finds no violation, so a cell or member it *skips* is a check it did not make. Its skip boxes (`cellBox`, `bb2G`, `:1587`, `:1606`) must be supersets. They are (`GrownBounds`, `:403-427`, mitre points plus a 1e-6 pad), but they belong on the obligation list.

## 3. The planar proof, restated so that it can be checked

Notation: component O with outline edges (3D float vertices); slab |n·p - d| <= delta' with delta' = SlabDelta (`:776`); windows A, M, B as passed (`:1375`).

**Lemma P (intersection number).** Let Σ be the 2-chain of every drawn triangle of O, under *any* triangulation by the faces' own vertices, oriented by each triangle's winding front. Its boundary ∂Σ is exactly the outline: interior edges cancel because both faces use the same two float vertices in opposite order (`:977-987`). Let γ be a line's passage through the closed slab, from the plane at +delta' to the plane at -delta', and σ = π(γ) its projection onto P. Suppose:
- (i) Σ lies strictly inside the open slab;
- (ii) π(∂Σ) does not meet σ, except for edges whose projection lies outside π(L ∩ slab), the skipped ones;
- (iii) some point of σ's connected component of the plane minus π(∂Σ) has degree d(q) >= 1, where d(q) is the sum over faces of the winding number of the face's projected boundary around q.

Then γ crosses Σ with algebraic intersection number d >= 1, so at least one crossing goes into a triangle's winding front: the line is blocked from that side.

*Proof.* Homotope γ, keeping its endpoints, to "down the fibre at γ's start, then along the -delta' plane". The homotopy sweeps the vertical curtain over σ, which misses ∂Σ by (ii). The endpoints miss Σ by (i). The horizontal leg misses Σ by (i). The vertical leg crosses Σ with intersection number d(π(γ0)), and d is constant on the component by (ii) and at least 1 by (iii).

This replaces the header's argument (lines 54-76: "the surface is some graph over the polygon"), which needed every fan triangle to turn the same way. The lemma needs only the winding numbers. Since every face has passed the fan check (`:2078-2085`), all winding numbers are non-negative, and `PointInConvex(centroid, face)` (left of every edge, `:1501`) gives winding at least 1 for that face, with no convexity assumption. **Exact fan signs remain necessary**, because they are what makes the other faces' winding numbers non-negative.

The code's conditions map onto the lemma as follows:

- (i): every vertex distance is at most delta, and delta' = delta + 1e-6. **Gap**: delta' = 0 when the computed delta is 0 (`:776`), while the true vertex distances can differ by about 5e-11. Fix C3: always pad.
- σ is contained in C: the exact identity "proj(conv(X ∪ Y) ∩ slab) = hull of the crossings at ±delta'" (`:1327-1365`). Clipping to cross(W, T) and to π(L ∩ slab) is valid when W is strictly on its side or W = S (`:1427`), because the passage then lies between W and T inside the convex leaf L. The leaf region's lines are moved out by delta'·\|cos\| (`:2200`), which makes it a superset. All exact claims.
- (ii): `SegHitsGrown(.., EPS_COVER)` returns false only if the segment stays outside C's edges pushed out by 0.1, a superset of the 0.1-neighbourhood. Skipped edges come from `:2244-2251`.
- (iii): the centroid of C is in a face, with slack 1e-7 (`:1501`). The slack is harmless because no counted outline edge lies within 0.1 of C: a point 1e-7 away is in the same component.
- `EPS_BOUNDS` and the bounding-box tests play no part: they only reject.

**Both ways**: forward needs a component with S and W in front and T behind; reverse needs one with T in front and S and W behind (`:2536-2587`). A camera at a, before S on the line, is then in front of the forward plane and cannot be inside the brush of that face. The same holds for b after T. The "camera inside a detail brush" case is covered.

## 4. Per-decision table

eps_dist is the rounding bound of a computed `Dist` for coordinates up to 2^15: 4.7e-11. The worst observed error of a cross-section point against exact rationals was 1.3e-6, over 4,000 grazing segments with both ends 0.05 to 0.06 from the plane (`xs_err.py`). The a-priori bound is 1.6e-4 for a world-diagonal segment (113,512 units) with both ends 0.05 from the slab.

Status: (a) provable as written, needing only a written bound; (b) provable after the named change; (c) not provable in its present form.

| # | Decision (file:line) | Exact claim it rests on | Arithmetic and current margin | Required margin | Status and change |
|---|---|---|---|---|---|
| D0 | Drop T: `flow.cpp:864-875`, `mergeflow.cpp:869-875, 896-900` | Every line seen from either end, through the chain, crosses conv(S), conv(W), conv(T) in that order. | The windows come from the flow: `ChopWinding` keeps points within 0.01 without a split point and returns NULL when nothing is beyond +0.01 (`flow.cpp:134-149`); a separator is accepted with pass points down to -0.01 (`:313`), so a target loses lines to depth 0.01·(1 + λ), where λ = \|source→target\| / \|source→pass\| is unbounded; `CONTAIN_EPS` 1e-6 skips arrivals "contained" within 1e-6 (`mergeflow.cpp:63, 392`); `BasePortalVis` drops portals with front parts up to 0.01 (`flow.cpp:1369, 1381`). | Windows must be supersets: the loss must be <= 0 after rounding. | **(c)**. Counterexample shape in section 5. **(b)** after F1 to F4 (section 5) plus A2. |
| P1 | Face eligibility, geometry (`:2043-2090`) | The face's projected boundary has non-negative winding everywhere (fan triangles all clockwise from the front); the face lies within 0.5 of its plane. | Fan sign `t = n·((pk-p0)×(pk+1-p0))` (`:2080`) in double from float inputs: the differences are exact; the products round; a near-degenerate triangle can get the wrong sign or 0. | The sign must be exact. | **(b)** C4: filtered exact orient predicate (double with error bound, then exact expansion). Init-time only. |
| P2 | Face eligibility, material (`:492-526`, `:634-700`, `:2047`) | The engine draws the face opaque, from its front (both sides with `$nocull`), always. | Not arithmetic. | n/a | **(c)**: a semantic claim about shaders. Known holes in section 6. Change C8: whitelist plus audit. |
| P3 | Component and outline (`:937-1042`) | Interior edges cancel exactly (same two float vertices, opposite directions, each occurring exactly once). | Exact comparison of float positions held as doubles. Exact. | none | **(a)**. |
| P4 | Slab thickness (`:1017-1040`, `:776`) | All vertices lie strictly inside \|dist\| < delta'. | dlo/dhi carry eps_dist; pad 1e-6 when delta > 0; **no pad when delta == 0**. | pad > 2·eps_dist (about 1e-10) | **(b)** C3: always pad by 1e-6 (or by a bound derived from X_MAX). No cost: walls square to P do not move. |
| P5 | Side tests `AllBeyond` (`:1391-1395`) | Every vertex of A has dist > delta' (W the same, or same == true); every vertex of B has dist < -delta'. | Margin `EPS_SIDE` 0.05 against eps_dist 4.7e-11. | > eps_dist | **(a)**. (E3 is separate: 0.05 is not a near-plane clearance.) |
| P6 | Cross-sections `CrossSection` (`:1343-1365`) | The computed hull contains proj(conv(X ∪ Y) ∩ slab). | Points are rounded either way by up to 1.6e-4 (bound); the `Hull2` chain's `<= 0` (`:298, :303`) can pop a true vertex that lies within about 3e-11; the interior filter (`:282`, 1e-7·ext² against rounding 4.4e-16·ext²) never drops a hull vertex. | Contain the exact set: an outward error of at least 0. | **(b)** C2: push every hull edge out by eps_xs = 1e-3 (a bound for X_MAX = 2^15; derive it from A1). A certified superset. |
| P7 | Clip to cross(M, B) and to the leaf region (`:1418`, `:1427-1432`, region built at `:2188-2228`) | The passage lies in each set, so it lies in their intersection. | The intersection of two sets that are each rounded both ways can lose a spike of length eps/sin(θ/2) at a corner of angle θ: with eps = 1.6e-4 that exceeds `EPS_COVER` 0.1 for θ < 0.2 degrees, which grazing cross-sections reach. The leaf region uses helper coordinates of 1e6 and 1e7 (`:2195`, `:2211`), so its lines carry about 2e-9. | Every operand a superset, so the intersection is a superset (no Hausdorff argument needed). | **(c)** as written for sharp corners; **(b)** with C2 (grown hulls) plus C5: move each leaf-region line out by eps_R = 1e-7, and let `ClipLeft` keep points within eps_clip of each line. |
| P8 | Bounds pre-check (`:1467-1470`) | Filter only. | none | none | **(a)**. After C2, set the leaf-case tolerance to `EPS_BOUNDS` >= eps_xs + eps_R (2e-3 already is). |
| P9 | Outline edges skipped on the leaf's walls (`:2244-2251`, used at `:1477`) | π(E) lies on or outside the true region π(L ∩ slab) (lines moved by delta'·\|cos\|), so the curtain over σ cannot meet E. | `<= 0.0` on lines rounded to about 1e-11 (axial integer walls exact): an edge truly 1e-11 inside the region can be skipped, leaving a crack C can cross. | Exact against the *true* region. | **(b)** C6: filtered exact predicate in 3D on the float inputs: n_l·π(v) <= d_l - delta'·\|n_l·n_c\| for both endpoints. Flush walls (square to P, vertices on the wall plane) stay exact, so `hall_detail_flush` still drops. The clip uses the *grown* region (C5) and the skip the *exact* one; both are needed. |
| P10 | Outline test `SegHitsGrown` (`:1476-1489`) | dist(π(∂Σ \ skipped), C) > 0. | Margin `EPS_COVER` 0.1 against at most about 1e-10 of rounding in `lim`, `pp` and `qq` (an edge whose distance is near 0.1 is the only one where a sign can flip). The box pre-filter at `:1482-1486` is exact in L∞. | > 0 once C is a certified superset (C2, C5). | **(a)** after C2. `EPS_COVER` could then drop to 1e-3 for more drops; not needed. |
| P11 | Centroid in a face (`:1492-1503`) | d(q) >= 1 at some q in σ's component. | Slack 1e-7 < 0.1; the centroid is inside conv(C) within 1e-11. | slack + 1e-11 < `EPS_COVER` | **(a)**. |
| P12 | Composition, both ways (`:2562-2586`) | Lemma P one way with S, W, T, the other way with T, W, S; any two components. | none | none | **(a)**. |
| H0 | Member eligibility (`BuildDispMember`, `:1088-1228`) | Every engine cell, projected along "up", is strictly convex and turns clockwise, so every triangle under either diagonal faces up; heights within \|engine - model\|. | Cell-corner margin `2·EPS_LATERAL·(\|e1\|+\|e2\|) + 4·EPS_LATERAL² + EPS_CELL` (`:1220-1223`): the perturbation bound is correct; double rounding of `turn` is about 1e-10 against `EPS_CELL` 0.02. | margin > perturbation + 1e-10 | **(a)**, *given* E5' (\|engine - model\| <= `EPS_LATERAL` in every direction). |
| H1 | Sewing (`:2362-2400`), overlap split (`:2404-2423`) | Each sewn grid edge's vertices are identical *in the engine* on both sides, and each edge is matched exactly once, so ∂Σ is the unsewn edges. | Exact equality of the *model's* positions. Multiplicity is guarded only indirectly: three members sharing one edge would be skipped by both partners, but their quads overlap and the group splits. | Bit-exactness (E5); multiplicity 1. | **(c)** without E5 (section 7). With E5, **(a)** plus C9 (assert multiplicity 1 explicitly). |
| H2 | Projection P = hull(proj(S ∪ T)) (`:1640-1656`) | Exact identity. | About 1e-11. | superset | **(b)** C2: grow P by eps. |
| H3 | Outline test (`:1658-1667`) | π(∂Σ) misses P. | `EPS_COVER` 0.1 against `EPS_LATERAL` 0.01 + 1e-10. | > `EPS_LATERAL` + eps | **(a)** under E5'. |
| H4 | Centre over a cell (`:1679-1701`) | Degree >= 1 on P. | Model cell with slack 1e-7; the engine cell may sit 0.01 away; the component argument needs 0.01 + 1e-7 < 0.1. | as stated | **(a)** under E5'. |
| H5/H6 | S above, T above (`SideOfSurface`, `:1575-1626`, called at `:1709`, `:1715`) | Every point of conv(S) lies strictly above every layer over it (n = 0). | Each cell is grown by `EPS_GROW` 0.011 against `EPS_LATERAL` 0.01 + clip rounding of about 1e-11; heights compared with the cell's highest corner + `EPS_H` 0.1, against engine height error <= 0.01. Skip boxes are supersets (mitre + 1e-6). | grow > `EPS_LATERAL` + eps; `EPS_H` > `EPS_LATERAL` + eps | **(a)** under E5'. |
| H7 | Cutting plane Q (`:1719-1813`) | conv(S ∪ T) ∩ Q lies strictly under every layer over it, and over at least one (degree >= 1). S lies behind Q and T in front: the offsets sit at least 0.125·gap >= 0.025 inside (sMax, tMin), or `EPS_SIDE` for the grid-point plane. | Section by crossings plus a hull; the same 1e-11 class; `EPS_H` 0.1. | as H5 | **(a)** under E5'; C2 (grow the section) for the record. |
| H8 | W in place of S (`:2612`) | W lies after S on every line. | none | none | **(a)**. |

Directed rounding (`fesetround`) is **not** recommended. It needs `#pragma fenv_access(on)`, which disables optimisation across the file, plus MXCSR switching on every call. The a-priori bounds above sit 10^3 to 10^9 below the margins they must fit in. Outward offsets by a fixed eps derived from A1 give the same guarantee for free. Exact arithmetic is needed only for the three sign questions at init (fan signs, skip predicates, sewing multiplicity, done as filtered predicates) and, after F2, for separator verification in the flow.

## 5. The blocker: the flow's windows are not supersets

**Counterexample shape.** Take source window S on the base portal and pass window W on the next portal of the chain, with W adjacent to S (two portals of one cluster meeting at an edge, which is common). Then |source→pass| can be tiny while |source→target| is large, so λ is large. `ClipToSeperators` forms a plane through a source edge and a pass vertex. It accepts the plane when the other pass vertices are at d >= -0.01 (`flow.cpp:310-321`). Say one is at d = -0.008. A line from a source point at d = 0 through that pass vertex reaches the target at d = -0.008·λ, but the target is chopped to the part beyond about 0: the line is cut out of T. With λ = 50 that is 0.4 units at T. The plane test then makes it about 0.4 at the occluder, which is four times `EPS_COVER`.

Now put a detail wall in the current cluster that closes the hall except for a 0.3-unit gap along the hall's side wall. That gap is exactly where the lost lines pass, because separators are built from portal edges, which run along the hall's walls. Every line inside T meets the wall more than 0.1 from its outline, so `Occluders_Block` returns true. The visible lines through the gap were already outside T, and the pair is dropped. Without `-occluders` the pair stays, because T is non-empty. This is not measured; test T2 below is the write-first reproduction.

**Changes (F1 to F4)**, in both `flow.cpp` and `mergeflow.cpp`:

- **F1. Outward chops.** Classify against d + eps_chop with no band: FRONT if > 0, BACK if < 0, ON only when exactly 0. Generate a split point for every sign change and keep FRONT and ON. The result contains the exact chop by {d >= 0} as long as split rounding (about 1e-11) < eps_chop (keep 0.01). This changes `ChopWinding` (`:118-197`), `Chop` (`mergeflow.cpp:166-225`), and the "no points beyond +eps" early drop at `:146-149`.
- **F2. Separators verified exactly.** Keep a candidate plane only if, *for the rounded plane actually used*, every source point has d <= 0 and every pass point has d >= 0, by a filtered exact predicate, with at least one pass point > 0. A verified plane is a true separator whatever its rounding, so a line from s through p has d_t >= d_p >= 0 at the target, and nothing is amplified. The degenerate-plane skip (`length < ON_VIS_EPSILON`) is conservative and stays.
- **F3. Merge flow containment and hulls.** `Contains` must require containment shrunk by eps (an inward test), not grown by 1e-6. `MakeConvex` must round outward (push hull edges out by eps).
- **F4. Early-outs.** Grow the sphere radii (`flow.cpp:829-845`, `SetPortalSphere`) by eps. Make `BasePortalVis` (`:1366-1385`) test against -eps on the keep side.

What is proven after F1 to F4 plus A2: every flow window contains the crossings of every line through the raw portal chain, as long as the chain exists in the flow's search. The remaining flow obligation is chain completeness: a segment from A to B crosses a portal sequence the flow walks. That holds when clusters are convex (A4). With visclusters (fightspace3 has 208) a straight line can leave a cluster and re-enter it, and whether the flow walks such a chain was not established. This is a pre-existing question about the base PVS, not about the occluders.

**Cost**: unknown and must be measured. Windows grow by at most 0.01 per chop and fewer separators are accepted, so expect a handful of pairs gained per map and a small rise in vis time. `vvis_pvs_compare.py` on the four maps with both flows, plus `vvis_cpu_time.ps1 -Extra '-threads','1'`, measures it. **The change alters the default flow's lump even with `-occluders` off.** The byte-identical-to-master property in `docs/vvis_occluders.md` ends, which is the owner's call. The honest framing: today's base PVS is not sound either, at the 0.01·λ scale, inherited from stock.

## 6. Materials: not provable, only auditable

`s_MatRules` is a blacklist over an allowlist of shader names. No proof is possible. The best available is an audit: every key a whitelisted shader reads is accounted for against the SDK shader source. That source is not in this tree; `src/public/materialsystem/imaterial.h:355-386` lists the flags. Holes found by reading, in **both** vvis and the checker, so the checker cannot catch them:

- `$ignorez` (`MATERIAL_VAR_IGNOREZ`): drawn without depth test or write, so geometry drawn later overwrites it. Treat as see-through.
- `$wireframe` (`MATERIAL_VAR_WIREFRAME`): see-through.
- `$flags`, `$flags2` and the `_defined` variants: numeric bitfields that can set TRANSLUCENT, ALPHATEST, IGNOREZ, NO_DRAW, WIREFRAME, VERTEXALPHA or NOCULL without the named key. The material system parses them; I believe so but did not verify it (the materialsystem source is not here).
- A `MaterialModify` or `MaterialModifyAnimated` proxy: `material_modify_control` can set any variable, `$alpha` included, at run time. The proxy rule only matches the text "alpha" in keys and values, and such a proxy block usually has neither.
- A proxy whose `resultVar` is `$no_draw`, `$nocull`-adjacent or any flag variable: not caught; only "alpha" and "$translucent" are matched.

**Change C8.** Whitelist every key a material may contain (the `%keywords`, `$basetexture`, `$surfaceprop`, ...). Any unknown key, any `$flags*`, any `Proxies` block outside a short audited list (`TextureScroll`, `AnimatedTexture` on a non-alpha texture, ...), or `$ignorez`/`$wireframe` makes the face non-occluding. The checker gets the same table, written apart. Cost: fewer occluders (measure with `-v`); no time. This is the strongest available statement: "opaque under the audited semantics of N keys of 6 shaders", not "proven".

## 7. Displacements: proof hinges on bit-exactness

The layer-counting proof (header lines 78-106) is sound, and so are its margins under E5'. Sewing is different. It turns two members into one surface only if the engine's vertices on the shared edge are identical. `BuildDispMember` reproduces `GenerateDispSurf` operation for operation, under precise float semantics. Whether the shipped engine does the same is a property of `engine.dll`'s compile flags: x87 extended precision in 32-bit builds, FMA under `/arch:AVX2` with `/fp:fast`, or reassociation would each break it. A 1e-5 slit is a slit.

Options:

1. **Establish E5**: disassemble `CCoreDispInfo::GenerateDispSurf` (or its inlined copy) in the shipped x64 `engine.dll` (REA is available) and confirm scalar SSE single-precision ops in source order, with no `vfmadd` or x87. Do this per supported engine branch.
2. **Without E5**: drop sewing, so every member is its own group. The proof then needs only E5' (positions within `EPS_LATERAL`). Cost: `valley_disp_sewn`-type drops are lost. Measure how many of fightspace3's 37,250 displacement drops come from multi-member groups (count by group size under `OCC_PROFILE`) before choosing.

E5' itself (within `EPS_LATERAL` 0.01) follows from E5, or from any engine build that computes the same expressions in float or wider without catastrophic reordering. It is still an assumption.

## 8. Proposed changes, in order

| C | Change | Where | Cost |
|---|---|---|---|
| C1 | Input-range scan (A1); derive eps_dist, eps_xs and eps_R from the actual max coordinate; turn off past 2^16. A static check (a `run_suites` line) that every decision-path file keeps the precise/contract pragmas (A3). | `Occluders_Init` | none |
| C2 | Push every convex set that must contain lines out by its bound: cross-section hulls, `P`, the Q-sections. | `CrossSection`, `HeightfieldBlocks` | about 5-10% of the cross-section cost (hulls have about 8 vertices); a share of the occluder test, which is 19% of the exact flow on d1_trainstation_03 |
| C3 | Always pad the slab (`SlabDelta`). | `:776` | none |
| C4 | Exact fan-orientation signs. | `:2078-2085` | init only |
| C5 | Leaf-region lines moved out by eps_R; `ClipLeft` keeps within eps_clip. | `:2195-2218`, `:312-328` | none |
| C6 | Exact skip predicate against the true region, in 3D. | `:2229-2253` | init only |
| C7 | E2 validator: descend each used face through the tree with exact classification; any non-solid leaf whose interior it meets and which does not list it makes the face non-occluding (counted in the log line). | `Occluders_Init` | init only (about 30k faces, depth about 20) |
| C8 | Material whitelist (section 6), mirrored in the checker. | `s_MatRules`, `ScanKeys`; checker | none; fewer occluders |
| C9 | Assert each sewn edge is matched exactly once. | `:2362-2400` | none |
| C10 | A2: measure eps_prt and grow initial windings by it. | `vvis.cpp` load | unknown, small |
| C11 | F1 to F4 (section 5). | `flow.cpp`, `mergeflow.cpp` | **must be measured**; changes the default lump |
| C12 | (Optional, E3) a strict-camera mode: S and T must clear the occluder by >= 16 units, enough for the near plane at 7 units over a 63-degree half-diagonal FOV. | `AllBeyond` margin | fewer drops near portals; measure |
| C13 | (Optional) a certificate: `-occluderdump` also writes, per dropped (cluster, S, W, T), the component or group and the C polygon. A Python checker re-verifies each drop in exact rationals (Lemma P's conditions, the outline distance, the centroid's face) from the BSP alone. This makes the occluder step *machine-checked* independently of vvis's floating point; the flow step stays proven by construction (F1 to F4). | dump plus a new checker mode | offline; about 1 ms per drop in Python: fine on the HL2 maps, about an hour for fightspace3's 1.6 M (shard it) |

What is proven after C1 to C11, with E5 established or sewing dropped:

> For maps satisfying A1, A2 and A4, under E1, E2 (now machine-checked by C7), E4, E5/E5' and E6, and the stability convention, and for materials whose semantics match the audited whitelist, the PVS that `vvis_optix -occluders` writes contains every pair Visible(A, B) as defined in section 1 for camera points at least `EPS_SIDE` from the occluders, with E3 only for cameras farther than the near plane. Every occluder-step margin is a certified inequality, not a sample.

Not covered: E3 for free cameras unless C12 is on, E7 (reflections), visclusters' chain completeness (A4), and the materials' true runtime behaviour.

## 9. Tests that fail when an assumption breaks

These follow the testing rule: each protects a measurable behaviour, and the write-first ones should fail today on their own.

- **T1 (write first, flow)**: a synthetic .prt (`make_corridor_prt.py`-style) with a pass portal sharing an edge with the source and a separator whose pass vertex sits at -0.005. `vvis_chain_line.py` shows a line through the chain; the flow drops the target today. Protects F1 and F2; breaks if anyone reintroduces the band.
- **T2 (write first, occluder plus flow)**: a fixture where a detail wall leaves a gap of a few tenths of a unit hugging the hall wall at a portal edge with a long lever. Expected: the pair is kept. Today the pair is predicted dropped; this is not verified (nothing was run). If the reproduction cannot be built, section 5's counterexample is wrong and the claim must be withdrawn.
- **T3 (write first, materials)**: fixtures `hall_detail_ignorez`, `_wireframe`, `_flags_translucent` (`$flags 2097152`), `_materialmodify`, `_proxy_nodraw`: each expected kept. vvis removes them today (predicted from the code). Plus a checker `--disable-rule` variant for each new rule.
- **T4 (E2)**: a post-compile BSP edit that removes a detail face from one leaf's face list. vvis must leave it out (log count) and keep the pair.
- **T5 (A1)**: a map with a vertex past the range: `-occluders` turns off with the message.
- **T6 (predicates)**: `vvis_optix -occselftest` feeds adversarial near-degenerate inputs (collinear fans, edges 1e-12 off a wall, grazing cross-sections with sharp corners) and compares each predicate and each grown hull with a rational recomputation written apart in Python. Protects C2 to C6; fails if a filter's error bound is wrong.
- **T7 (E5)**: the REA disassembly check, recorded in `docs/vvis_occluders.md` with the engine build it was done on. Re-run per engine update. Where the in-game probe recipe allows, also dump one displacement's vertices from the running engine and compare them bit for bit with `BuildDispMember`.
- **Kept as is**: the sightline suite (`hall_detail_flush` must still drop after C5 and C6: this guards the exact skip), the `OCC_VERIFY` drop check, and the sampled checker. Sampling stays useful as a guard on the model (materials, E5): the proof covers the arithmetic, not the model.

## 10. What I could not establish

- Whether the counterexample of section 5 occurs on any measured map. It follows from the code, but nothing was run. T2 decides it.
- The cost of F1 to F4 on the PVS and on vis time.
- Engine facts: `$flags` parsing and `$ignorez` depth state in the material system (source not in this tree); displacement-to-leaf association (E6); bit-exactness of the engine's displacement vertices (E5); whether the engine triangulates world faces as fans (no longer needed after Lemma P); the reflection view's PVS.
- eps_prt, the gap between .prt windings and the BSP's leaf boundaries (A2).
- Chain completeness of the flow with visclusters (non-convex clusters): a pre-existing question about the base PVS.
- Whether VBSP's leaf face lists satisfy E2 on real maps. C7 measures it; if many faces fail, the occluder set shrinks.
- The measure-zero convention is a definition, not a theorem. If the owner wants every single line, the flush-wall rule (`hall_detail_flush`) and every exact boundary argument must go.
