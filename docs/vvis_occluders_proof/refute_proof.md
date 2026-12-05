# Adversarial review of design_proof.md (#192, "from sampled to proven")

Scope: design_proof.md against `src/utils/vvis/occluders.cpp`, `flow.cpp`, `mergeflow.cpp` (master 51d0de9b), `src/utils/vbsp/{portals.cpp,faces.cpp,detailobjects.cpp,writebsp.cpp}`, `.agents/scripts/vvis_occluder_check.py`. Nothing in the repository was edited or built. Experiments (scratch, beside this file): `plane_side.py` (faces lying wholly behind their own plane, four maps), `prt_plane_off.py` and the design's own `comp_stats2.py` output (`fs3_stats.txt`, `fs3novc_stats.txt`), `clip_sliver.py` / `clip_sliver2.py` (ClipLeft rounding).

## Verdict

The design is right that `-occluders` cannot be proven today, and its flow finding (section 5) holds. But several steps it marks provable, (a) or (b), rest on an engine model and a portal-file model that are wrong or never stated. Fixing those adds required changes the design does not list. Two of its own proposals (C5's eps_R and C10's in-plane growth) are contradicted by its own scratch measurements, and C10 conflicts with C6. The theorem in section 8 is also misstated: as written it is false even for the stock PVS, because of objects linked to the leaf their origin is in.

Severity: **high** = a step marked (a)/(b) is false, or the theorem misses a real in-game artifact; **medium** = an obligation or assumption the design never states; **low** = imprecise but harmless, or sub-pixel.

## Holes

### R1 (high, proof; low on the measured maps). The engine culls whole faces by the side of their own dplane, not only by triangle winding

- Claim: E1, "culled only by the winding of its triangles". P5, "(a)": S and W clear the slab by `EPS_SIDE`, so a camera before S sees the face's front.
- Code: the slab is centred on the vertices' distance range (`occluders.cpp:1037-1040`), and the side test is `dist_mid > delta' + 0.05` (`:1379`, `:1391`). Faces are accepted up to `EPS_SLAB_MAX` = 0.5 off their plane (`:174`, `:2076`).
- Engine (Source `gl_rsurf.cpp`, from memory; the source is not in this tree): every non-`SURFDRAW_NOCULL` world face goes through a CPU test before it is rasterised. For a detail or leaf face, the test is `DotProduct(MSurf_Plane.normal, modelorg) - dist < BACKFACE_EPSILON` with `BACKFACE_EPSILON` = 0.01 in magnitude. For a node face, it is the node-plane side combined with `SURFDRAW_PLANEBACK`. MSurf_Plane is `dplanes[face.planenum]`. Confirm this with REA on the shipped `engine.dll`.
- Counterexample: a one-sided component whose vertices all lie behind their own dplane, `dhi < -0.06` (allowed up to -0.5). A camera at dplane distance d with `dhi + 0.05 < d < -0.01` is in front of the slab, so vvis calls the line blocked. But it is behind the dplane, so the engine never draws the face. The reverse direction is still blocked by the wall's far face, so the forward line is the only visible one and the pair is dropped. The source window must lie partly inside that band. That happens when the base portal sits within ~0.06-0.5 of the face and nearly parallel to it, on the first step, where W = S.
- Measured (`plane_side.py`, usable one-sided faces, wholly behind the dplane): the worst is 0.0396 on fightspace3 (face 2942, range [-0.0396, -0.0080]). d1_03, d1_02 and coast have none past 0.0111. So the condition does not occur today; the code permits it.
- The checker shares the blind spot: it takes the front from the dplane normal but has no plane-side cull (`vvis_occluder_check.py:571-612`).
- Fix: in `AllBeyond`, also require dplane-distance > |BACKFACE_EPSILON| + margin for every vertex of S and W (forward) and of T (reverse) of one-sided components. Equivalently, widen each component's slab to contain dplane distance 0. Also confirm in the engine whether displacements are NOCULL. If they were culled by their base plane, a camera below the base plane but above a dipped surface would break the heightfield test the same way.

### R2 (high). The leaf clip and the flush-edge skip assume W, T are inside L. The `.prt` windings are not, and C5 and C10 cannot both hold

- Claim: section 3: "Clipping to cross(W, T) and to π(L ∩ slab) is valid ... because the passage then lies between W and T inside the convex leaf L. All exact claims." P7/C5 grows the leaf lines by eps_R = 1e-7. P9/C6 skips edges against the *exact* region.
- Fact: VBSP chops portal windings with a 0.1 band (`vbsp/portals.cpp:423`, `ChopWindingInPlace(..., 0.1)`; `ON_EPSILON` 0.1 in `common/polylib.h:37`). Points within 0.1 are kept, so a `.prt` winding can stick out of its leaf.
- The design's own scratch output shows .prt vertices outside a single-leaf cluster's bounding planes by up to **1.961e-01** on fightspace3_novc and 4.7e-04 on fightspace3 (non-axial planes). On *axial* planes the maxima are 1.25e-07 and 4.14e-07: even there, both exceed C5's eps_R = 1e-7. `prt_plane_off.py`: the portal plane itself is offset from its wall dplane by up to 4.1e-3 (non-axial, fightspace3_novc and d1_trainstation_03).
- Consequence: a flow line through the part of W or T that sticks out runs outside L. Its slab passage can lie outside the clipped C, and across a "skipped" edge sitting on L's wall. Both the clip (P7) and the skip (P9) lose their premise. A superset clip needs L grown by the measured stick-out, ~0.2. A sound skip then needs the edge outside that grown region, so `hall_detail_flush`-type drops stop on any wall where windows stick out.
- Alternatively, argue with real lines, which do stay in L. That needs A2 in its strong form ("every real line crosses the .prt windows"), and R3 shows A2 is not met. The design's sentence "the clip uses the grown region (C5) and the skip the exact one; both are needed" holds only if every relevant passage is inside the exact region. The design never establishes that.
- Fix (choose one): (a) clip every flow window to the exact closed leaf region before use, then argue with real lines plus a repaired A2; (b) build the flow's portals from the BSP's own leaf faces, so W, T ⊂ L by construction; (c) grow L by a measured bound and give up flush skips there. Measure first how many drops each choice keeps.

### R3 (high). A2/C10 cannot be satisfied by "grow initial windings in their plane"

- Claim: A2 ("crosses ... inside the .prt winding grown by eps_prt in its plane"), C10 ("measure eps_prt and grow initial windings by it; unknown, small"), section 10 ("eps_prt ... unmeasured").
- What the measurement covered: the design's scratch measurement covered only the harmless direction (`.prt` outside the leaf). The direction that loses lines was not measured:
  - (i) `ChopWindingInPlace` with the 0.1 band generates no split point between an ON point and a BACK point. That drops a sliver up to 0.1 deep from the true node face, the same mechanism as section 5's F1, inside VBSP.
  - (ii) `WindingIsTiny` deletes any portal with fewer than 3 edges longer than 0.2 (`portals.cpp:431, 488-500`; `EDGE_LENGTH` 0.2, `brushbsp.cpp:658`). A real opening 0.15 x 100 units has no portal at all, and no growth recreates it.
  - (iii) The normal offset of up to 4.1e-3 between a portal plane and its wall moves a grazing line's crossing by 4.1e-3·tan θ, without bound. In-plane growth by a constant does not cover that.
- Consequence: the section-5 counterexample exists at the 0.1 scale with no lever arm and after F1-F4. A detail wall in K closes the hall except for a gap aligned with a sliver that VBSP's chop removed from T (or from the portal into K). Every line through the `.prt` windows is blocked, the real line through the gap is visible, and the pair is dropped. Without `-occluders` the pair stays.
- Fix: the flow's initial windings must be derived from, or certified against, the exact leaf faces: exact polygon-of-leaf-boundary per portal, tiny portals restored. C10 as written does not close A2. Note also that growing windows (C10) makes R2 worse.

### R4 (medium-high). The theorem's Surf(B) includes objects linked by origin. Detail props vanish through occluders, and the theorem is false as stated

- Claim: section 1 defines Surf(B) as including "entities whose leaf list contains a leaf of B", and Soundness as "Visible(A, B) ⇒ B ∈ row(A)". Section 8 claims this after C1-C11.
- Fact: VBSP bins every detail prop and detail sprite to the single leaf of its *origin* (`vbsp/detailobjects.cpp:417-430, 502, 534`, `ComputeDetailLeaf(pt)`). The client draws detail objects per visible leaf. A grass sprite or detail model whose origin is in B can reach back across T and through the detail wall in K, into space A sees.
- Then Visible(A, B) holds by the design's own definition (a point of B's object, seen from a). The flow never examines that line: it ends in K and does not cross T. So no flow, sound or not, can deliver the theorem.
- Why `-occluders` makes it worse: stock culls B only when T itself is unseen. `-occluders` culls B with T wide open, behind a wall that may stand 0.05 in front of T, while grass behind the wall still pokes through to the near side. This is new "geometry vanishes" behaviour, the one unacceptable error.
- Fix:
  - Restate the theorem per drawn object: every object point y seen from a is drawn, which needs y to lie in a cluster the object is linked to. That holds for bbox-linked objects (static props, entities), E2 faces and E6 displacements.
  - Add a pass for origin-linked objects. After the flow, for every detail object of cluster B whose extent (model bounds or sprite size) reaches cluster K, set row(X) |= B for every X with K ∈ row(X), before the cross-check. Alternatively, never let an occluder drop a T whose far cluster has detail objects within their extent of T.
  - Cost: small; measure the pairs restored.

### R5 (medium). Lemma P's "any triangulation" is not what the engine draws for faces with primitives

- Claim: section 0.1 and Lemma P: "does not even depend on how the engine triangulates a face"; "under *any* triangulation by the faces' own vertices".
- Facts: the engine draws a face that has `dprimitive`s from the primitive's index list. This repository's VBSP writes `PRIM_TRILIST` primitives for T-junction sewing (`vbsp/faces.cpp:1464-1475`). Stock or third-party BSPs may hold strips, or `vertCount > 0` primitives with their own `primverts`. `occluders.cpp` never reads primitives, and the design states no obligation on them.
- Lemma P needs the drawn triangles to form a 2-chain whose boundary is exactly the face polygon: every side used once, every diagonal twice in opposite order, only the face's own vertices. That is a property of each primitive and must be checked.
- Fix (init only, exact, combinatorial): a face with a primitive is an occluder only if the primitive is TRILIST or TRISTRIP, has `vertCount == 0`, and its oriented edge multiset reduces to the polygon's sides.
- Related, low: `occluders.cpp:2068-2070` deliberately accepts fans whose zero-area triangles carry T-junction vertices. That is exactly VBSP's "unsewn" seams, which `faces.cpp:1428-1437` reports when the primitive budget overflows. The GPU discards a zero-area triangle, so the drawn coverage cracks along an edge the outline calls interior (sub-pixel sparkles). The stability convention ("every crack is open") does not cover raster cracks of a closed mesh. State the exclusion, or put the sides of such fans on the outline.

### R6 (medium). Materials: what vvis reads at compile time is not what the engine draws at runtime

- Section 6 and C8 audit the VMT vvis reads: pak first, then gameinfo search paths (`occluders.cpp:540-561`). The runtime material can differ:
  - the engine's real search order for the map pak (the comment "as the engine mounts it" is unverified);
  - `custom/` folders and addons, GMod's mounting of other games, `sv_pure` off;
  - dx-level fallback blocks, which name another shader (the shader whitelist checks only the top-level name, `:742`, `:523`);
  - `$fallbackmaterial`.
- The stock PVS has no material dependency. Default-on adds one, and the section 8 assumption list does not name it.
- C8 whitelists *keys*. It must also whitelist *block names* (fallback shader blocks) and reject `$fallbackmaterial`.

### R7 (medium). The induction measure does not decrease for non-convex clusters

- Section 1 argues "by induction on the number of clusters the segment crosses ... [a, x) is shorter". With visclusters (208 on fightspace3), [a, x] can already have crossed B's cluster, so the count does not drop. "Shorter" is not well-founded over a continuum.
- Induct instead on the number of portal crossings. [a, x] excludes at least the crossing of T, because x lies before T for both tests.
- Separately, for a multi-leaf or viscluster K (no leaf clip), x need not lie in K. The proof must take "x lies in some cluster K', drawn by induction", which E2 then needs for K' too.

### R8 (low-medium). C13's cost estimate is unsupported

"About 1 ms per drop in Python" exact rationals, against components of up to 1,465 faces (`fs3novc_stats.txt`), so thousands of outline edges per drop, each a rational segment-versus-grown-polygon test. Expect 10-100 ms per drop. That is roughly 4-45 hours for fightspace3's 1.6 M drops, not one. Measure it before relying on it as the machine check.

### R9 (low). Leaf and node frustum culling uses short boxes truncated toward zero

E1's "drawn whole" also needs every leaf's stored box to contain the leaf. VBSP copies float bounds into shorts with truncation (`vbsp/writebsp.cpp:146-147`, `VECTOR_COPY`). Those bounds come from portal windings (`portals.cpp:561-575`), which can miss 0.1 slivers (R3). So a box can be up to about 1 unit short on half its sides. At a screen edge, the occluder's leaf can then be frustum-culled while B, which `-occluders` removed, leaves void instead of B. This needs the engine's load-time handling confirmed; add it to the E-list.

### R10 (low). Model misstatements that do not break soundness

- "Detail does not split the BSP" (Cam(A)): Source detail brushes do split the tree. The inside of a detail brush is a solid leaf with cluster -1, from which the engine draws without a PVS. The camera set is a harmless superset.
- E7 lists the 3D skybox as outside the claim. It is inside it: a straight-line view from a camera point in the skybox's clusters, which Lemma P covers.
- P10/H5 say "skip boxes are supersets (mitre + 1e-6)". For corners with d < 1e-6, `GrownBounds` pads 1e3·g, which is smaller than the mitre. It still contains the Minkowski g-neighbourhood, which is what soundness needs. Reword it.

## Checked and found sound (not holes)

- Lemma P's intersection-number argument. "Left of every edge implies winding ≥ 1" for a non-convex face. Non-negative winding from the fan check, given exact signs (P1/C4).
- `SegHitsGrown` errs on the safe side (pushed-out half-planes ⊇ 0.1-neighbourhood).
- The heightfield layer-counting argument. Its EPS_GROW / EPS_H margins hold under E5'.
- The `ShapeCover` cache: an obligation section 2 does not list. Its key (n, d, o, SlabDelta) determines everything `CoverCommon` reads. It is reset per call and per direction (`:2535`, `:2565`), and uses are sorted by shape. Sound.
- The mightsee / `p->portalvis` prune stays sound with occluders, because a drop in p's own flow covers a superset of the lines.
- F2's verified separators do stop the λ amplification.
- ClipLeft rounding: clip lines through or near a vertex at |x| ≤ 9,000. In 300,000 trials (`clip_sliver2.py`) they produced 405 short edges and no reflex turn. In another 200,000 (`clip_sliver.py`), `SegHitsGrown` never missed a segment through C's middle. Convexity of C after `ClipConvex` is still an unstated obligation. Re-hulling C, or certifying it, closes it.

## Changes this review adds to the design's list

| | Change | Closes |
|---|---|---|
| N1 | One-sided components: S, W (forward) and T (reverse) must clear the face's own dplane by > \|BACKFACE_EPSILON\| + margin. Confirm the epsilon, and displacement NOCULL, in `engine.dll`. | R1 |
| N2 | Make the flow's windows lie inside their leaves (exact clip, or BSP-derived portals). Recompute which flush skips survive. | R2 |
| N3 | Replace C10: certify each portal against the exact leaf boundary, and restore deleted tiny portals and chopped slivers. | R3 |
| N4 | Per-object theorem. A post-flow pass for origin-linked detail objects whose extent leaves their cluster. | R4 |
| N5 | Exact check of every face primitive's index chain (TRILIST/TRISTRIP, `vertCount == 0`, boundary = polygon). State or exclude the zero-area T-junction fans. | R5 |
| N6 | Runtime-material assumption in the E-list. C8 also whitelists block names and rejects `$fallbackmaterial`. | R6 |
| N7 | Induct on portal crossings; state x ∈ K' for clusters with no leaf clip. | R7 |
