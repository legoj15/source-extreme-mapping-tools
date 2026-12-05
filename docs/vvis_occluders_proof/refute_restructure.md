# Adversarial review of design_restructure.md (#192, "sampled" to "proven")

Read: the design; `src/utils/vvis/occluders.cpp` in full (master 51d0de9b); the call sites `flow.cpp:752-887` and
`mergeflow.cpp:855-904`; `docs/vvis_occluders.md`; the checker's material scan; VBSP `detail.cpp` (face filtering),
`portals.cpp` / `brushbsp.cpp` (tiny portals), `staticprop.cpp` (prop leaves), `disp_vbsp.cpp` and
`public/disp_tesselate.h` / `disp_common.cpp` (displacement tessellation). Scripts (read-only, exact rationals where
it matters):
- `C:/Users/legoj/AppData/Local/Temp/claude/s/588920680145/scratchpad/d192/refute_sep_amplification.py`
- `C:/Users/legoj/AppData/Local/Temp/claude/s/588920680145/scratchpad/d192/refute_c6_cost.py`

Verdict: the design does not reach "proven". Its arithmetic analysis is mostly right. But its main window-error fix
(B1 + C1) is unsound, shown by a counterexample. Its theorem also leaves out three engine behaviours, each of which
draws a cluster based on something other than the cluster of the visible point: the 3D skybox's vis origin, static
prop leaf lists, and near-plane clearance under ceilings. In each of these, a pair the design would call
proven-hidden is visible in game.

## Holes, most severe first

### 1. B1 + C1 are unsound: the error of the separator clip is amplified and never budgeted (critical)

The claim (sections 1 B1, G2, P6, C1) is that every true crossing lies within eps_n of the flow's window, where eps_n
is the off-plane offset of the raw .prt vertices (at most 4.1e-3, measured). So r = eps_n·(3 + D/g) < EPS_COVER makes
a drop safe.

Why that is wrong: the windows passed to `Occluders_Block` are not the raw portals. T is `stack->pass` after
`ClipToSeperators(source, prevstack->pass, ...)` twice (`flow.cpp:853-863`; `mergeflow.cpp:866-869`), and W is the
previous step's clipped pass. A separator plane runs through an edge of S and a vertex of W. If S is eps off-plane,
the plane rotates, and at T it moves by about eps·(shadow width)/(distance from S to W). For close S and W that is
far more than eps_n. The relation B1 needs, "true crossing within eps_n of the clipped window", was never measured;
only the raw .prt offsets were. In-plane undershoot (VBSP's float split points) was not measured either.

Counterexample (`refute_sep_amplification.py`, exact rationals, a 2D section of a prismatic chain):
- Windows: .prt S on x=0, W on x=16, both y in [0,64]; raw T on x=500, y in [-4000,4000]. The true S' is S moved
  0.004 along its normal, which is under the design's own measured 4.1e-3.
- The flow clips T to [-1936, 2000]. The true line through S' (top) and W' (bottom) reaches the raw T at -1936.484,
  which is **0.484 outside the clipped T**.
- A detail wall has faces at x=250 (forward) and x=258 (reverse). Each has its outline edge 0.101 beyond C, so each
  passes EPS_COVER. The true line crosses 0.133 and 0.141 beyond those edges: **clear both ways**.
- C1 computes D = 3936, g = 500, r = 0.0446 < 0.1, so the drop is kept. The real error at the slab is 0.234, which
  scales like eps·shadow/L_SW, not eps·(3 + D/g).

Axial portals are safe in practice: with 4e-7 offsets, a 0.1 error needs a shadow above 2.5e5·L_SW units. Non-axial
chains with L_SW under about 80 units are not.

The prism alternative fails the same way: it thickens the clipped T, not the true one. The same applies to H6/H9,
which use the clipped S, W and T.

Fixes, any one of:
- Hand the test windows chopped only by planes (no separator clip); then eps_n does bound them, at a cost in drops.
- Rebuild the separators for the test's copy from S and W inflated by eps_n.
- Carry an explicit per-separator bound eps·(1 + 2·d_T/d_SW).
- Snap .prt windows onto their dplanes at load, and measure the undershoot as well.

### 2. The 3D skybox is drawn with the sky_camera's PVS from a moving eye (critical)

The design's section 1 says the camera cluster is the cluster of the view origin. That is false for the 3D skybox.
As I recall SDK 2013 `game/client/viewrender.cpp`, `CSkyboxView::DrawInternal`:
- moves the eye to `sky_camera.origin + view_origin / scale`;
- then calls `render->ViewSetupVis(false, 1, &m_pSky3dParams->origin)`, the PVS of the fixed sky_camera point (the
  "BUGBUG" comment there).

The client source is not in this repo, so this is to be confirmed. If it holds, the skybox eye ranges over a box
1/scale the size of the map (about ±1024 units for a 16k map at scale 16), but the row used is the sky_camera
cluster's.

Shape: skybox buildings (detail) or skybox displacement hills hide a skybox cluster from the sky_camera cluster, and
-occluders drops the pair. The player moves sideways or up, the skybox eye clears the hill, and the cluster behind it
is missing. Stock VVIS rarely hits this because skyboxes are open structurally. With occluders on by default, every
outdoor map with skybox detail or terrain is exposed. E1-E9 do not cover it; E6 names only water reflections.

Fix: find the sky_camera entities, flood their area, and run no occluder test in clusters of a 3D-skybox area. More
generally, list every view whose PVS origin differs from its eye: skybox, water reflection, shadow depth.

### 3. Static props are drawn by their collision-hull leaves, not where their geometry is (high)

The design's (V) takes b to be "anywhere ... an entity's geometry can be", and the proof that (V) suffices assumes
that the object holding the visible point b is drawn once cluster(b) is in the row.

For static props this is false:
- VBSP computes a prop's leaf list from the **collision model's** AABB and convex hull (`staticprop.cpp:1578-1590`,
  `CollideGetAABB` on `GetCollisionModel`).
- That list is stored in the lump (`m_FirstLeaf` / `m_LeafCount`, `:1669-1670`), and the engine draws the prop when
  one of those leaves is visible. The engine side is to be confirmed by REA.

Shape: a tree whose trunk collision lies in cluster B behind a detail wall from A, while its foliage overhangs into C,
which A sees clearly. Stock VVIS draws the tree, because the portal flow ignores the detail wall and B is in A's row.
With -occluders, B is dropped and the tree vanishes from plain sight.

This is a new popping class. The checker never samples prop geometry, so it could not have seen it.

Fix: make each removed pair also satisfy (V) for the render bounds of the static props listed in B, or re-list props
by render bounds (a VBSP change), or keep pairs that hold a prop whose render box reaches a visible cluster.

### 4. E5 is false for players: the eye is 8 units below a ceiling, and R_near is 11.2 to 15.3 (high)

The design says "the player hull (16 units sideways, 8 vertically) and collision provide it for players only" and
recommends option A, "as stock". But 8 < R_near:

| Screen | R_near (zNear 7) |
|---|---|
| 4:3, FOV 90 | 11.21 |
| 16:9 | 12.79 |
| 21:9 | 15.25 |

Standing, the eye is at 64 and the hull top at 72. Ducked, the eye is at 28 and the hull top at 36. Either way the
eye is 8 units below a ceiling the hull touches.

Looking up obliquely, a near-plane corner passes through a ceiling 8 units above the eye. In a vent or crawlspace
with a detail ceiling, those pixels show the room above. Stock VVIS draws that room, because detail does not cut the
flow. -occluders drops it, so the pixels show void. Duck-jump view lag can also put the eye inside the ceiling brush.

So for detail geometry, E5 is a new assumption, not "the same as stock" (stock needs it only for structural walls,
where nothing lies behind). Option A's collision filter (C8) does not touch this. Only R_near in the side margin
(option B) would, and its "about 13" is too small for ultrawide screens and for point_camera / point_viewcontrol FOVs.

### 5. `$nocull` is taken from any nested block: anti-conservative, and the checker shares it (medium-high)

`ScanKeys` recurses into every block (`occluders.cpp:644-646`) and ORs `f.nocull |= KeyOnStrict(k)` (`:672-673`). The
checker does the same (`vvis_occluder_check.py:252-270`).

"Any block counts" is conservative for see-through flags. For `$nocull` it adds occlusion, so it is not. A `$nocull 1`
inside any of these makes vvis treat the face as two-sided while the engine culls its back:
- a fallback block (`LightmappedGeneric_DX8 { }`) or a GPU/dxlevel conditional that does not apply at run time;
- a patch's `replace { }`, which does nothing when the include lacks the key.

The reverse instance then "blocks" lines that pass through the back of the face. The design's P1 calls the material
model "validated against stdshaders" but misses this asymmetry. The sampled checker cannot catch it, because it
shares the rule.

Fix: read `$nocull` from the root block only (and a patch's `insert`), and treat conditionals as off.

### 6. Material values changed at run time (MaterialModify) are not caught (medium)

`Proxies { MaterialModify {} }` (or `MaterialModifyAnimated`) has no "alpha" in any name or value, so `ScanKeys`
(`:642-653`) calls the material opaque. A `material_modify_control` entity can then set `$alpha` below 1 at run time,
and an alpha-modulated material draws translucent.

E1 as stated ("established by reading the stdshaders source ... no client material overrides") does not cover
map-driven var changes. Any proxy that can write an arbitrary var must count as alpha-capable.

### 7. C2's 3D wall skip rests on an argument that is false in projection (medium: unproven step)

The design moves the skip test to 3D ("an edge counts as on the wall only when it truly is") and keeps the
justification "skipped edges lie on or outside L, and C is inside L".

But C is clipped to R, the leaf region whose lines were moved out by sd·|cos| (`:2200`). An edge exactly on a wall
tilted against P projects up to 2·sd·|cos| *inside* R: up to 0.7 units at sd 0.5 and 45°. So C can cross a skipped
edge without leaving R, and "C crosses no outline, so one point decides" (P11) no longer holds as stated.

Today's 2D "<= 0" test never skips such edges, so today is conservative. A 3D separation argument (sheet ∪ ∂L
separates front from back) seems true in my sketches, including the one-sided wedges past the edge, but the design
does not give it.

Until that lemma is written and checked, or the 3D skip is limited to walls square to P, C2 changes behaviour on an
unproven step.

### 8. The proof that (V) suffices assumes the face at y* is listed in the leaf just before y* (low-medium)

The argument says "cluster(y*) is in Row(A), so y*'s face is drawn". That needs the face to be listed in the leaf
that holds y* - ε. The design's E4 states only the converse ("listed ⇒ drawn").

VBSP's `MergeFace_r` classifies with a 0.001 epsilon (`detail.cpp:113`). A face that pokes into a leaf by less than
0.001 is not listed there. The strip can be wide in-plane when the face crosses a node plane at a shallow angle.

Separately, `clusterComps` adds a whole component to a cluster when one of its faces is listed there
(`occluders.cpp:2147-2149`). That is fine only through this same unstated listing lemma.

### 9. Faces with dprimitives are drawn with a triangulation the fan check does not cover (low-medium)

The fan check (`:2078-2085`) validates only the fan from vertex 0. A face with `numPrims > 0` is drawn from
LUMP_PRIMITIVES / PRIMINDICES on PRIMVERTS.

With vertices up to 0.5 off-plane, the projected polygon can be non-convex, so a primitive triangle can fold even
though the fan does not. That breaks P4's graph argument.

The design concedes "only sufficient for the fan" but proposes no change. Read the primitives and check every drawn
triangle, or refuse faces that have primitives.

### 10. E3 as worded ("full grid resolution, two triangles per cell, no re-tessellation") is false (low)

The engine and VBSP tessellate through `TesselateDisplacement` with `m_AllowedVerts` (`disp_tesselate.h:189-203`,
`disp_common.cpp:1269-1296`). That is node fans, with vertices next to lower-power neighbours made inactive.

It is rescued by VBSP's `SnapRemainingVertsToSurface` (`disp_vbsp.cpp:442-512`). That moves each inactive vertex onto
the coarse mesh, so the per-cell [cmin, cmax] model still holds, but only up to the float rounding of the snap.

The REA check proposed in C7 would report "re-tessellation present" and push toward needlessly dropping seams. Restate
E3 as "drawn surface = a per-cell triangulation of the stored grid" and budget the snap rounding: a few 1e-3 at 16k,
inside EPS_LATERAL and EPS_H but not stated.

### 11. -occluders turns B0 and B1 from per-cluster slack into per-line requirements (medium-low)

The design files B0 and B1 as "stock, not ours to prove". Stock VVIS needs one window per chain to be non-empty; a
line missed by the windows is usually covered by another chain. The occluder test drops on the lines inside the
windows, so every missed clear line becomes a hole.

Example: `WindingIsTiny` (`brushbsp.cpp:659-679`) drops any portal with fewer than three edges longer than
EDGE_LENGTH, so a 100 × 0.15 slit portal disappears (`portals.cpp:431`, `:488-498`). Stock still draws the far room
through the detail wall. With -occluders the slit shows void.

The theorem must state B0 and B1 per line and own them.

### 12. Default-on changes more than rendering (scope, low)

`CalcPAS` builds the PAS from the PVS (`vvis.cpp:623-672`), so sound routing shrinks. The server's PVS checks (entity
transmission, NPC "player in PVS" gates) change too.

VRAD's PVS light culling and this repo's bspwalk tier A and #102 face removal would consume the occluder PVS. #102
could even remove a face that a drop relied on, for a camera in an unreachable cluster.

None of this is in the theorem. The owner has to accept it explicitly.

### 13. C6's cost is understated by about two orders of magnitude (low)

`refute_c6_cost.py` measures 14.8 ms in Python Fractions for one direction's two cross-section hulls alone, with an
axial frame (the easy case).

That gives at least 13 CPU hours for fightspace3's 1.6 M certificates before the clips, the leaf clip and the
outline test, against the design's "minutes to tens of minutes per map".

### 14. R_near is not a constant (low)

R_near is 15.25 at 21:9, and grows without bound for point_camera / point_viewcontrol FOVs, which mappers set. Any
margin built on "about 13" (C8 option B) is unsound for those views.

### 15. Rasterizer watertightness across materials is assumed (low)

The design's line "bit-identical shared edges are watertight" holds only when both faces' vertex shaders transform
positions bit-identically. A component joins coplanar faces of different shaders: LightmappedGeneric, UnlitGeneric,
WorldVertexTransition, VertexLitGeneric. This is probably true in practice, but it is unstated and unverified.

## Claims checked and found sound (no hole)

- G1, G3, G4 and the monotone filters (G5).
- The first-step `same` logic in both flows (pointer equality; `P->leaf` is the cluster entered).
- The reverse-direction M side test (`:1394-1395`).
- P4/P11 coverage, including overlapping faces and self-overlapping fans; the front-crossing direction follows from
  the graph argument.
- P8 and P13.
- H5, H7, H8, H10.
- The r ≤ eps_n·(1 + D/g) vertex-perturbation bound itself: the design's 3 + D/g is looser, but only for raw windows.
- C3 is needed and sufficient against the engine's dplane back-face test, since BACKFACE_EPSILON 0.01 is below 0.05.
