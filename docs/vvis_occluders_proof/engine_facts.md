# Engine facts behind design_192 (#192), checked against the shipped binaries

> **Read `engine_facts_verified.md` with this file.** Each fact below was re-checked by an independent verifier against the same binaries; its corrections (F1 NaN clause, F19 vehicle near plane 6.0, F20 no FOV clamp in HL2DM, F24 misnamed functions, F11/F13/F16 raised to established) are recorded there and take precedence over the wording here. The index pickles the scripts build (`*.pkl`) are not in the repository; `peidx.py` rebuilds them.

2026-12-05. A read-only audit. Every claim in `docs/vvis_occluders_proof/design_192.md` (sections 1.3, 1.4, 4 step 1 and 5) and in the `refute_*.md` files that depends on engine behaviour was checked against the shipped x64 binaries listed below.

**What counts as evidence.** A fact is marked established only when one of these supports it:
- disassembly of the shipped binary, with addresses and constants read from its data;
- the SDK 2013 source on this disk (`E:/GitHub/source-sdk-2013`, commit 11a677c3), for client and server code that was also matched in the binary.

The leaked 2007 engine source (`E:/GitHub/SourceEngine2007/src_main/engine`) was used only to find where to look. Where a claim rests on it alone, the claim is marked partly or not found.

## Method

The REA MCP could not decompile here:
- `binary_overview` returned provider_unavailable (Ghidra and IDA not configured, Hopper unsupported);
- `execute_rizin_command` returned ERR_REA_WINDOWS_NATIVE.

All evidence is therefore x64 disassembly read by hand. It was produced with capstone 5.0.7 and pefile, using the scripts in `docs/vvis_occluders_proof/engine_tools/`:
- `peidx.py` indexes functions from `.pdata`, RIP-relative references, calls and strings;
- the rest are helpers: `around`, `jmpref`, `vcall`, `vtslot`, `rawscan`, `rawdis`, `findconst`, `writers`, `cvrefs`, `reach`, `callargs`.

Functions are named from three sources: VPROF strings and assert strings in the binary; their call structure compared with the leak and the SDK; and RTTI complete-object locators for vtables. Addresses are virtual addresses at the image base 0x180000000.

## Binaries

| Binary | Size | Date | sha256 |
|---|---|---|---|
| SDK Base 2013 MP `bin/x64/engine.dll` (main evidence for the engine) | 5,211,744 | 2025-02-18 | adba182f610ae3ccac3e42430e23c3eefc3f5f3b6b36d1b7b09225ec6016c5a6 |
| SDK Base 2013 MP `bin/engine.dll` (32-bit, not analysed beyond identification) | 4,288,096 | | e47af656... |
| HL2DM `bin/x64/engine.dll` (same code family; not separately analysed) | 5,216,920 | | 8cc17bcd... |
| HL2DM `hl2mp/bin/x64/client.dll` (main evidence for the client) | 6,420,120 | 2025-09-08 | 1c1955818a24f312dc1e5b5370e633e916235a0277cf73fc84daebfe35ee7d0f |
| HL2DM `hl2mp/bin/x64/server.dll` (main evidence for the server) | 10,696,344 | | 77d0a8858257f9dba062da91dd05e34991ddc763dc6fd219a5f3ef7780393c8b |

Notes on the binaries:
- The SDK install has no `hl2mp/bin`, so the client and server used are HL2DM's (steam.inf PatchVersion 10889068, appID 320).
- The client's build path string `C:\buildworker\rel_multiplayer_win64\build\src\game\client\viewrender.cpp` matches the SDK 2013 MP tree.

## Summary table

| ID | Fact | Status |
|---|---|---|
| F1 | Leaf (detail) faces: CPU backface cull `dot(n,eye)-dist < -0.01` skips the face; NOCULL faces skip the test | established |
| F2 | Node (structural) faces: drawn only on the eye's side of the node plane, `dot >= 0` = front, no epsilon, no NOCULL exception; UNDERWATER faces skip the side test | established |
| F3 | NOCULL (0x200) is set at load from the material's IsTwoSided (`$nocull`); computed once, not per frame | established |
| F4 | Displacements have no CPU plane or backface test; they are drawn whenever their leaf is visited and in the frustum | established |
| F5 | The eye used for F1/F2 (modelorg) is the view origin of the world list being built | established |
| F6 | PVS marking: one row per vis origin (up to 32), ORed; cluster -1 (eye in solid / outside) or r_novis marks everything; r_lockpvs freezes | established |
| F7 | Node frustum boxes: the BSP's short mins/maxs, converted to float without padding; small subtrees (halfdiag <= 50) and nearly-same-size children are never frustum-culled | established (nodes); leaves partly |
| F8 | Main view: SetupVis uses the CViewSetup origin (or custom origins) via ViewSetupVisEx | established |
| F9 | 3D skybox: ViewSetupVis with the fixed sky_camera origin, area bits cut to the sky area, zNear 2.0, eye = origin/scale + sky origin | established |
| F10 | Water reflection: no SetupVis; reuses the main view's marks, drawn from the mirrored camera | established |
| F11 | Water refraction and reflective/refractive glass views: no SetupVis | partly (source plus an exhaustive vcall scan) |
| F12 | Shadow-depth views call SetupVis with their own origin | established |
| F13 | Monitors (point_camera): ViewDrawScene, hence SetupVis, with the camera's origin and FOV | partly (source; the path ends in the established F8 site) |
| F14 | m_ActiveVerts = m_AllowedVerts at load; tessellation skips inactive vertices | established |
| F15 | Displacement vertices are recomputed by the engine from base face plus dispverts (CCoreDispInfo::Create, GenerateDispSurf), float32, unoptimized, source order | established |
| F16 | Displacements are listed in the leaves the collision tree's AABB touches (shared list for render and collision) | partly |
| F17 | Static props are added to the leaves listed in the static prop lump | established |
| F18 | Detail props are binned by the lump's m_Leaf (their origin leaf), drawn within cl_detaildist when the leaf is in the world list | established (source + strings) |
| F19 | Near plane: VIEW_NEARZ = 7.0 (main view); 2.0 in the skybox | established |
| F20 | FOV: server clamps fov_desired to [75, 90]; client scales FOV by aspect ratio; point_camera FOV is mapper-set | established (clamp); partly (scaling) |
| F21 | Server entity transmission: entities in the player's sky area are always sent (area match), others by IsInPVS; the server does not add the sky_camera's PVS | established (refutes refute_exact-checker H2's server sentence) |
| F22 | Multicast (sounds, temp ents) uses the PVS or PAS row of the origin's cluster | established |
| F23 | Static primitive path: a face with primitives is drawn from the first primitive's index list as a triangle list | established (static path); dynamic path partly |
| F24 | Other engine PVS consumers: GetPVSForOrigin / CheckOriginInPVS (server interface), voice, debug | established (exist); semantics partly |
| F25 | Frustum culling and area culling only remove more; closed areaportals | partly / not examined |
| F26 | Rasterizer watertightness (E6) | not_found (not checkable from these binaries) |

## F1. Leaf face backface cull (E2, refute_exact-checker H5, refute_proof R1)

**Statement.** In `R_DrawLeaf`, each detail (leaf-listed) face is handled as follows:
- If it is not yet visited this frame and has SURFDRAW_NOCULL, it is drawn.
- Otherwise `d = (ny*oy + nx*ox) + nz*oz - dist` is computed, where o is modelorg. The face is skipped when d < -0.01, and drawn when d >= -0.01 or d is NaN.

**Status.** Established.

**Evidence** (engine.dll x64):
- `R_DrawLeaf` is at 0x1800df950; its detail-face loop is the fragment at 0x1800dfa41. It is called from `R_RecursiveWorldNode` at 0x1800e0732.
- The loop:
  - tests and sets a per-surface visited bit;
  - tests `flags & 0x200` and branches straight to draw if set;
  - otherwise loads the plane normal and dist and modelorg (globals at 0x180596d50, 0x180596d54, 0x180596d58);
  - computes the dot in scalar SSE float32, in the order `ny*oy`, plus `nx*ox`, plus `nz*oz`, minus dist;
  - does `comiss` against the constant at 0x18038da88 = 0xBC23D70A = -0.01f, then `jb` (skip when below);
  - draws via `R_DrawSurface` at 0x1800dfb30.
- The node-surface loop in the same leaf path only marks faces visited (count at leaf+0x48). It draws nothing.
- Related convars: r_drawleaf 0x18069a9a4, drawworld 0x18069a9a0, r_drawfuncdetail 0x18069a9a8.
- Other users of the -0.01f constant:
  - 0x1800db917: brush-entity batch backface. The shadow-depth flag in r12d disables it.
  - 0x18012223d: shadow manager, ±0.01.

**Effect on design.**
- E2 is confirmed, epsilon included.
- The test runs in float32 with that operation order. A prover that wants "drawn" must keep a margin for float32 rounding of a dot product of coordinates up to 16384; "the vertices are 0.01 in front in exact arithmetic" is not enough near the boundary.
- Fix H5 as proposed (every vertex of S and M at least 0.01 in front, in interval arithmetic), with that float32 slack added.

## F2. Node face side rule

**Statement.** In `R_RecursiveWorldNode`:
- It returns at solid leaves (contents 1).
- It returns at nodes or leaves whose visframe is not the current r_visframecount.
- It frustum-culls with `R_CullNode` (F7).
- At a node: if the plane is axial, `dot = modelorg[type] - dist`; otherwise the float dot product minus dist. `side = (dot < 0)`.
- Each face on the node is drawn if it was visited and either:
  - it is SURFDRAW_UNDERWATER (0x20000), which skips the side test; or
  - its PLANEBACK bit, `(flags >> 6) & 1`, equals side.
- There is no epsilon and no NOCULL exception.

**Status.** Established.

**Evidence.**
- `R_RecursiveWorldNode` at 0x1800e0580: contents == 1 returns; `[node+4]` is compared with r_visframecount at 0x180775394.
- The side computation and the face loop follow the call to R_DrawLeaf at 0x1800e0732.
- The topview variant is at 0x1800e0980; the shadow-depth no-cull variant is at 0x1800e0770.

**Effect on design.**
- A node face counts as drawn from a camera only when the camera is strictly on the face's own side of the node plane. A camera exactly on the plane counts as front (dot >= 0).
- A `$nocull` node face is not drawn from behind (confirms H5 "Related").
- UNDERWATER node faces are drawn from both sides. That is conservative for the prover, since it only adds drawn faces.
- The certificate must treat node faces as front-only, with their face plane being the node plane.

## F3. Where NOCULL comes from

**Statement.**
- SURFDRAW_NOCULL is set at map load from the material's IsTwoSided (`$nocull`).
- SURFDRAW_TRANS (0x20) is set from texinfo SURF_TRANS (0x10) or IsTranslucent.
- The flags are computed once, not each frame.

**Status.** Established.

**Evidence.**
- 0x1800fa410 is the Mod_ComputeBrushModelFlags equivalent. It clears with `and dword [surf], 0xffffaddf` (clears 0x5220), then:
  - material vfunc +0x108 (IMaterial index 33, IsTwoSided) sets 0x200;
  - texinfo flag 0x10, or vfunc +0x88 (index 17, IsTranslucent), sets 0x20;
  - vfunc +0xa8 (index 21, HasProxy) is also consulted.
- The vtable indices match `public/materialsystem/imaterial.h` in the SDK.
- No per-frame writer of 0x200 was found.

**Effect on design.**
- The checker's material table must read `$nocull` from the material, as the script already does.
- `$nocull` matters only for leaf faces (F1), not node faces (F2).
- A material proxy cannot toggle NOCULL at run time.
- A runtime material change (refute_proof R6) can change TRANS, but not the cull. Whether a material that becomes translucent through a proxy still draws its opaque pass was not examined.

## F4. Displacements are not CPU-culled by plane (resolves H10)

**Statement.** Displacements in a visited leaf are added to the draw list after only two checks: the visited bit and a translucency branch. There is no plane, backface or winding test on the CPU. Culling of back-facing displacement triangles is left to the GPU's winding cull, which `$nocull` disables.

**Status.** Established.

**Evidence.**
- `DrawDisplacementsInLeaf` at 0x1800db730:
  - leaf displacement count at leaf+0x4e, first index at leaf+0x4c;
  - the index list at worldbrush+0x1b0;
  - visited bitset test, then TRANS test, then add to the opaque sort list at 0x1800d10c0;
  - no comiss and no plane load.

**Effect on design.**
- H10 is resolved. A displacement triangle is drawn from any eye in a visited, frustum-passing leaf, subject only to rasterizer back-face culling by winding.
- A certificate that uses a displacement as a front-crossed opaque surface is sound under winding alone.

## F5. modelorg is the view origin

**Statement.** `R_BuildWorldLists` sets modelorg to the view origin passed in, then recurses.

**Status.** Established.

**Evidence.**
- `R_BuildWorldLists` at 0x1800def88:
  - copies the origin into modelorg (0x180596d50);
  - if r_frustumcullworld (ConVar 0x18069a828) is 0, suppresses frustum culling;
  - selects one of three recursions: shadow-depth 0x1800e0770, normal 0x1800e0580, topview 0x1800e0980.
- `R_SetupAreaBits` is at 0x180113f00.

**Effect on design.** The F1 and F2 tests use the rendering camera of each view: the mirrored camera for a reflection (F10), and the scaled sky eye for the skybox (F9). They do not use the vis origin.

## F6. PVS marking

**Statement.**
- `Map_VisSetup` takes up to 32 origins; extra origins are clamped. For each origin it finds the leaf and cluster.
- `Map_VisMark`:
  - does nothing if r_lockpvs is set;
  - does nothing if the sorted cluster list equals last frame's;
  - otherwise increments r_visframecount;
  - marks every leaf and node if any cluster is -1 (outside the world or in solid), or if r_novis or the force-novis flag is set;
  - otherwise ORs the PVS rows (CM_Vis, DVIS_PVS) of all clusters into one buffer and marks the leaves of set clusters and their parents.

**Status.** Established.

**Evidence.**
- `Map_VisSetup` at about 0x1801c90e8 to 0x1801c91ec:
  - `cmp` against 0x20 for the origin count;
  - calls CM_PointLeafnum 0x180169d80, leaf flags 0x180169a20 and leaf cluster 0x1801699a0;
  - tail-jumps (`jmp`) to `Map_VisMark` at 0x1801c8c00.
- `Map_VisMark`: r_lockpvs ConVar at 0x180775430 (parent pointer 0x180775468); r_novis at 0x1807753a0; row buffer rgCurrentVis at 0x180775748, size 0x2000.
- `CM_Vis` at 0x18016b170 RLE-decodes the row from the vis lump. Cluster -1 gives a zeroed row; the caller handles -1 before that.

**Effect on design.**
- A view's drawn world is the union of the rows of its vis origins.
- "A view in solid draws everything" is confirmed in the binary.
- r_novis and r_lockpvs are cheat convars, so they are outside the design's scope.

## F7. Frustum culling boxes

**Statement.**
- Node boxes are the BSP's short mins/maxs converted to float: center = (min+max)/2, halfdiag = max - center. No padding is added.
- After load, two subtrees are never frustum-culled:
  - a node with halfdiag <= 50 marks its children contents = -2, so no frustum culling happens below it;
  - a child whose halfdiag is within 5 of its parent's gets contents = -3, so culling is skipped at that node.
- `R_CullNode` tests center and halfdiag against the frustum planes.

**Status.** Established for nodes. Partly for leaves: leaf box loading was not disassembled separately.

**Evidence.**
- Load fragment at 0x1801030a1: `movsx` of the short mins/maxs, `cvtsi2ss`, center as times 0.5, halfdiag as max minus center.
- Small-node pass at 0x1801033b0: compares against 50.0f (0x18035bbc4) and 5.0f (0x180373c50).
- R_RecursiveWorldNode calls `R_CullNode` at 0x1801138d0 with g_Frustum at 0x18069a0f0, only when the clip mask is not 0x80000000 and contents >= -1. Contents -2 suppresses clipping.

**Effect on design.**
- R9 is confirmed: the frustum test uses the truncated short boxes VBSP wrote.
- If a node's stored box does not contain its faces, faces can be frustum-culled while visible. That is a VBSP-side property, and the same in stock.
- Frustum culling only removes faces. The prover must not rely on a face being drawn when the face lies outside its leaf's stored box. Either check box containment, or count only faces inside the box.

## F8. Main view vis origin

**Statement.** `CViewRender::SetupVis` passes either the custom vis origins (when their count is nonzero) or the CViewSetup origin (+0x40) to `render->ViewSetupVisEx`.

**Status.** Established.

**Evidence** (client.dll):
- `CViewRender::SetupVis` at 0x1801c9b00:
  - VPROF "CViewRender::SetupVis";
  - the render interface global at 0x1805a9bf0;
  - vfunc +0x150 (ViewSetupVisEx, as in `public/ivrenderview.h`).
- Callers:
  - 0x1801ca0b0, ViewDrawScene;
  - 0x1801bf770, `CShadowDepthView::Draw` (F12);
  - 0x1801ca340, the intro view: its own ViewSetupVisEx at 0x1801ca5be with the intro camera origin, then SetupVis at 0x1801ca706.
- An exhaustive scan of virtual calls through the render global found exactly three ViewSetupVis(Ex) sites: 0x1801c14c1 (skybox), 0x1801c9bff (SetupVis) and 0x1801ca5be (intro).

**Effect on design.** E5's "views take the row of their own origin" holds for the main view, the intro and shadow depth. It fails for the skybox and reflections (F9, F10).

## F9. 3D skybox

**Statement.** The skybox view:
- restricts the area bits to the sky_camera's area;
- sets zNear 2.0 and zFar 56755.84;
- renders from `eye = origin * (1/scale) + sky.origin`;
- marks vis with `ViewSetupVis(false, 1, &sky.origin)`, which is the fixed sky_camera point.

**Status.** Established.

**Evidence** (client.dll, fragment at 0x1801c13aa):
- GetAreaBits through render vfunc +0xe8; a temporary area mask with only the area at sky3d+0x18 set.
- `movss [this+0x68], 2.0f`.
- Scale at sky3d+8 (reciprocal), origin at sky3d+0xc.
- render vfunc +0xa8 (ViewSetupVis) at 0x1801c14c1 with count 1 and the sky origin pointer.
- Matches `viewrender.cpp:4870-4901`.

**Effect on design.**
- H2 of refute_exact-checker is confirmed in the binary.
- Every pair whose row is read from the sky_camera's cluster is reachable from a moving eye. Exclude the sky_camera cluster (or area) from drops, or take its P_A to be the whole reachable skybox volume.
- Near is 2 in sky units, which is 2/scale in the eye's units. The design's E4 near-plane bound does not cover the skybox.

## F10. Water reflection

**Statement.** `CAboveWaterView::CReflectionView::Draw`:
- sets up the view with the mirrored camera (SetupCurrentView with view id 3);
- temporarily sets r_visocclusion to 0;
- calls DrawSetup and DrawExecute.

It never calls SetupVis, so it reuses the current vis marks: the main view's row.

**Status.** Established.

**Evidence** (client.dll):
- The function at 0x1801bf2c0 calls DrawSetup at 0x1801c2be0 and DrawExecute at 0x1801c0f70.
- r_visocclusion ConVar at 0x180628d30.
- No ViewSetupVis(Ex) vcall appears within three call levels. The only +0xa8 vcall nearby, at 0x1801be52c, is through a different (telemetry) interface.
- The three-site scan in F8 excludes any other site.

**Effect on design.**
- H3 is confirmed. Reflected (bent) paths read the main view's row.
- No straight-segment certificate covers them. Keep pairs for clusters that see reflective water, or stop drops near them.

## F11. Refraction and reflective/refractive glass

**Statement.** These views also do not call SetupVis.

**Status.** Partly.
- The source (`viewrender.cpp:6036-6060` and the glass classes) shows no SetupVis call, and RTTI for the glass view classes is present in the binary.
- In the binary the claim rests on the exhaustive scan of ViewSetupVis(Ex) sites in F8, which found only three, none of them in these views. The view functions themselves were not disassembled.

**Effect on design.** Refraction draws what lies under the water plane, through the surface, using the main row. Straight-line segments through water are already straight-line pairs, so refraction adds nothing beyond F10. Glass reflections behave like F10.

## F12. Shadow-depth views

**Statement.** `CShadowDepthView::Draw` calls SetupVis with the flashlight or shadow origin, then SetupCurrentView with view id 7.

**Status.** Established (0x1801bf770 calls 0x1801c9b00).

**Effect on design.** Shadow depth reads its own origin's row. A wrongly dropped pair can lose a shadow caster, the same way it loses a drawn face. It is covered by the same straight-line argument from the light's origin. However, the engine's shadow-depth recursion skips the leaf face cull (F5 branch 0x1800e0770, F1 r12d flag), so faces are drawn from both sides there.

## F13. Monitors (point_camera)

**Statement.** `DrawOneMonitor` builds a CViewSetup from the camera's origin, angles and FOV, then calls ViewDrawScene, which calls SetupVis with that origin.

**Status.** Partly.
- `viewrender.cpp:3168-3224` shows it; aspect is 1:1 unless the screen aspect is used.
- In the binary the path ends at the established ViewDrawScene and SetupVis sites (F8). DrawOneMonitor itself was not located by address.

**Effect on design.**
- A point_camera is an eye at its own origin. Its P_A must include the camera's position, which the camera cluster's own P_A does if the camera sits inside a cluster's region.
- The server adds the camera's PVS for transmission (`info_camera_link.cpp:179`, source).

## F14. m_AllowedVerts

**Statement.** At load, each displacement's m_ActiveVerts (40 bytes) is copied from m_AllowedVerts. Tessellation then uses m_ActiveVerts and skips inactive vertices. There is no later activation: TesselateDisplacement has no caller other than the load.

**Status.** Established.

**Evidence.**
- `DispInfo_LoadDisplacements` at 0x1800ca0b0. At 0x1800caaf4 it copies 40 bytes from disp+0x1c0 to disp+0x198 for each displacement.
- It then calls `TesselateDisplacement` at 0x1800c21b0, whose only caller is the load. That function passes disp+0x198 as `m_pActiveVerts` into the tessellation template at 0x1800bf4a0.
- The maximum index count is (side-1)^2 * 6.
- The field is `m_AllowedVerts` in `src/public/bspfile.h:657`.

**Effect on design.** refute_exact-checker H1 is confirmed in the binary. The prover and the checker must tessellate with the allowed-vertex mask, as `TesselateDisplacement_R` does, and bound the drawn triangles, not the full grid.

## F15. Displacement vertex positions

**Statement.**
- The engine does not read final displacement vertex positions from the BSP. `CCoreDispInfo::Create` rebuilds them from the base face's four points and the dispverts.
- The render load and the collision load both call Create; the collision load requires pointCount == 4.
- `GenerateDispSurf` is compiled without optimization: scalar SSE float32, every intermediate stored to memory, in source order, no FMA.

The arithmetic, in order:
- `ooInt = 1.0f / (float)(postSpacing - 1)`.
- Edge interpolation: `endPts0 + segInt*j` through the helpers VectorScale 0x1801632e0, operator* 0x180159940, operator+ 0x180159970 and copy 0x180159910.
- Per vertex: flat position, then `+= elevation * normal` if m_Elevation is nonzero, then `+= SubdivPos`, then `+= FieldVector * FieldDistance`.

**Status.** Established.

**Evidence.**
- Create at 0x1801605a0. Callers: 0x1800ca0b0 (render) and 0x18016d460 (collision, after the pointCount check at 0x18016db64).
- GenerateDispSurf at 0x180160a60. The full disassembly is in `tools/gds.txt`.
- It matches `src/public/builddisp.cpp:1918-2000`.

**Effect on design.**
- E3'' is confirmed. The prover can reproduce the engine's float32 vertices exactly by emulating this sequence, and the checker already does so in numpy float32.
- Bit-equality of sewn edges between neighbours is not implied: each neighbour interpolates from its own corners and start index. It must be checked numerically, or covered with a gap tolerance.

## F16. Displacement leaf lists

**Statement.**
- Render uses the same per-leaf displacement index list as collision (worldbrush+0x1b0).
- The leak shows the list built by CDispLeafBuilder from the CDispCollTree AABB with BOX_ON_PLANE_SIDE.

**Status.** Partly.
- The shared list is established (F4).
- The builder was not found in the binary; only the string 'CM_DispTreeLeafnum' (referenced at 0x18016f9e8) points to it.

**Effect on design.** If the builder is AABB-based, a displacement is listed in every leaf its box touches, a superset of the leaves it occupies. That is conservative for "is the displacement drawn". The prover should not rely on any tighter listing.

## F17. Static prop leaves

**Statement.** At load, each static prop:
- gets a client renderable handle;
- if it should draw and its LeafCount is above 0, is added to the leaves listed for it in the static prop lump (`m_StaticPropLeaves[FirstLeaf..FirstLeaf+LeafCount)`);
- otherwise triggers the "Static prop in 0 leaves!" message.

The client draws renderables from the leaves in the world list.

**Status.** Established.

**Evidence.**
- engine.dll at 0x180205abe, prop stride 0xc0.
- Calls on the client leaf system at 0x1805218b0: vfunc 0 CreateRenderableHandle, vfunc +0x10 AddRenderableToLeaves.
- FirstLeaf at prop+0x40, LeafCount at prop+0x42.
- `clientleafsystem.cpp:1190` (source).

**Effect on design.**
- refute_restructure #3 is confirmed. Prop leaves are whatever VBSP wrote, which comes from the collision hull, not the drawn model.
- A prop whose drawn mesh reaches past its hull's leaves is listed only in the hull's leaves.
- The design must take prop visibility from the lump's leaf list, not from the model's bounds.

## F18. Detail prop leaves

**Statement.**
- Detail objects are binned by the lump's m_Leaf.
- `BuildDetailObjectRenderLists` enumerates the leaves of the current world list within a cl_detaildist (1200) sphere and draws the detail objects of those leaves.

**Status.** Established from source (`detailobjectsystem.cpp:1780-1801` and `2742-2841`), with the binary's VPROF strings confirming the functions exist:
- CDetailObjectSystem::EnumerateLeaf, referenced at 0x1800f9cb0;
- BuildDetailObjectRenderLists, referenced at 0x1800f8e8a.

The m_Leaf read itself was not disassembled.

**Effect on design.**
- refute_proof R4 is confirmed. A detail prop is drawn only when its origin leaf is drawn.
- Its geometry can extend into leaves the row does not include. That is harmless for occlusion, which only needs things to be drawn; it matters only if detail props were ever used as occluders, and they are not.

## F19. Near plane

**Statement.**
- Main view zNear = VIEW_NEARZ = 7.0.
- Skybox zNear = 2.0 (F9).
- The monitor's zNear comes from the main view (source).

**Status.** Established.

**Evidence.**
- client.dll CViewRender vtable at 0x18042e8e8 (RTTI). Index 27 (GetZNear, `iviewrender.h`) is 0x1801aac40, which returns the float at 0x180402a90 = 7.0.
- `view.h:26`.
- The skybox store is in F9.

**Effect on design.**
- E4's near value of 7 is confirmed.
- Any R_near bound must use 7 for the main view and include the skybox separately (2 in sky units).
- refute_restructure #4's figures (11.21 / 12.79 / 15.25) should be recomputed from near 7 and the actual FOV range (F20).

## F20. Field of view

**Statement.**
- The server clamps fov_desired to [75, 90].
- The client scales the horizontal FOV by the screen aspect (ScaleFOVByWidthRatio, source).
- point_camera FOV is mapper-set and not clamped.

**Status.** Established for the clamp. Partly for the scaling (source only).

**Evidence.** server.dll at 0x1801f9bd9: compares against 0x4b (75) and 0x5a (90). Matches `shared/gamerules.cpp:869-873`.

**Effect on design.**
- The near-plane half-diagonal must use the widest effective FOV. 90 degrees at 4:3 scaled to a wide aspect gives about 106 degrees horizontal at 16:9, more at 21:9.
- Monitor and zoom FOVs differ. A prover bound on how far the near plane reaches past the eye should be derived for the worst aspect ratio, or treated as a parameter.

## F21. Server entity transmission

**Statement.** In CheckTransmit:
- an entity whose area equals the player's skybox area is always transmitted;
- every other entity is transmitted if it is in the player's PVS (built by `SetupVisibility` from the eye origin, plus point_camera origins).

The server does not add the sky_camera's PVS.

**Status.** Established. This refutes the sentence in refute_exact-checker H2 that says the server adds the sky_camera's PVS.

**Evidence.**
- server.dll fragment at 0x1801ea895 (sv_force_transmit_ents ConVar at 0x1809b9160). skyBoxArea is at player+0xae8, compared with the entity's area at 0x1801eaa10 and 0x1801eab42.
- Matches `gameinterface.cpp:2593-2606`.

**Effect on design.** Sky entities are sent by area, so a wrong skybox drop cannot hide entities over the network. It hides only world faces and props on the client (F9). Elsewhere, a wrong drop also stops the entities in the dropped cluster from being sent.

## F22. Multicast

**Statement.** The engine's multicast recipient filter takes the origin's cluster row with CM_Vis in DVIS_PVS or DVIS_PAS mode.

**Status.** Established (engine.dll 0x18013c730: CM_Vis is called with r9d = usepas).

**Effect on design.**
- PAS rows are built from PVS rows (vvis's PAS step). A wrongly dropped pair also removes PAS reach through it, which cuts sounds and temp entities.
- PAS is a superset of PVS through one neighbour hop, so a pair dropped from the PVS may still be in the PAS. This is a consumer, not a correctness hole beyond the PVS one.

## F23. Primitives (refute_proof R5)

**Statement.** In `Shader_DrawChainsStatic`, a face with SURFDRAW_HAS_PRIMS (bit 15):
- reads only its first primitive (12-byte record: firstIndex at +4, indexCount at +6);
- emits `primindices[firstIndex + i] + startVert` (startVert at surf+0x18) as a triangle list, whatever the primitive's type or vertCount.

Faces without primitives are drawn as fans (0x1800da8b0).

**Status.** Established for the static path. Partly for the rest:
- The meaning of a bit-11 check that selects primitive 0 was not established.
- The dynamic path (a face with vertCount > 0 gets SURFDRAW_DYNAMIC; mat_forcedynamic) is from the leak only.

**Evidence.** 0x1800e2ab0 (the "BuildIndicesForWorldSurface" tag at 0x1800e301a).

**Effect on design.** The prover should accept a face with primitives only when it has exactly one TRILIST primitive with vertCount 0 and indices into the face's own vertices, and take its triangles from that list. Otherwise it should refuse the face, or draw it as the engine does (the first primitive read as a list).

## F24. Other engine PVS consumers

**Statement.** Besides rendering (F6) and multicast (F22), engine.dll calls CM_Vis or reads rows in:
- `GetPVSForOrigin` and `CheckOriginInPVS`, the server-interface entry points (0x180149ca0; the assert strings name them);
- the voice code (0x18013bf50, "Sending voice from" nearby);
- a debug leaf print (0x1800b6814, "Leaf %d, Area %d, Cluster %d").

On the server, `UTIL_FindClientInPVS`, `GetPVSForCluster` and `CheckBoxInPVS` (`util.cpp:2090-2330`, source) feed NPC AI, sounds and entity thinking.

**Status.** The consumers' existence is established. What each one does with a row was not followed in the binary.

**Effect on design.** A wrongly dropped pair changes gameplay as well as rendering: an NPC that cannot find its client, a missing voice or sound. Soundness of drops is a gameplay property, not only a visual one.

## F25. Area portals and frustum

**Statement.**
- `R_SetupAreaBits` (0x180113f00) builds the area mask from the view's leaf; the leak shows a flood through open areaportals, and a view in solid draws all areas.
- Frustum and area culling can only remove leaves from a row.

**Status.**
- Partly: the function exists and is called from R_BuildWorldLists.
- Not examined: the closed-areaportal case of refute_exact-checker H8.

**Effect on design.** H8 stands as a mapping-convention assumption until it is checked.

## F26. Rasterizer (E6)

**Status.** Not found. Watertightness of shared edges and the depth test are GPU and driver behaviour; nothing in these DLLs decides them.

## What was not done

- **No decompiler.** REA decompilation was unavailable (Ghidra and IDA not configured, Hopper unsupported, Rizin refused as non-native on Windows). All evidence is hand-read capstone disassembly, so it is open to reading errors where a function is long.
- **Displacement leaf-list builder (F16).** Not located in engine.dll. "AABB based" is from the leak.
- **Leaf box loading (F7).** Only node box loading was disassembled; leaf boxes were assumed to follow the same path.
- **Refraction and glass views (F11).** Verified only by source and by the exhaustive ViewSetupVis(Ex) vcall scan; the view functions were not disassembled.
- **DrawOneMonitor (F13).** Not located by address.
- **Detail prop m_Leaf read (F18).** Not disassembled.
- **Dynamic primitive path and mat_forcedynamic (F23).** Leak only. The bit-11 primitive selector is unexplained.
- **Other PVS consumers (F24).** What dynamic lights, the shadow manager, the server's NPC code and voice do with rows was not followed in the binary.
- **Closed areaportals (H8, F25).** Not examined.
- **Rasterizer (E6, F26).** Not checkable from these binaries.
- **Material proxies.** Whether one that changes translucency at run time affects the opaque pass was not examined.
- **32-bit binaries.** The 32-bit engine.dll and the 2017 sourcetest client.dll were only identified, not analysed; all facts are for the x64 binaries listed.
