# Engine facts (#192): the verifier pass

2026-12-05. Every fact of `engine_facts.md` was handed to a second agent that had to re-derive it from the binaries (pefile and capstone; REA could not decompile on this box) and was told to refute it. `confirmed: no` means the statement as written is wrong somewhere; the correction says where. A confirmed fact can still carry refinements.

## Verdicts

| ID | Audit status | Verifier | Statement |
|---|---|---|---|
| F1 | established | **not confirmed** | Leaf (detail) faces get a CPU backface cull: a face is skipped when float32 (ny*oy + nx*ox) + nz*oz - dist < -0.01, and drawn when >= -0.01 or NaN. Faces with SURFDRAW_NOCULL (0x200) skip the test. |
| F2 | established | confirmed | Node faces are drawn only when the eye is on the face's side of the node plane: side = (dot < 0), dot = modelorg[type] - dist for axial planes, else the float dot. dot >= 0 counts as front. There is no epsilon and no NOCULL exception. UNDERWATER (0x20000) faces skip the side test. |
| F3 | established | confirmed | SURFDRAW_NOCULL is set once at map load from IMaterial::IsTwoSided ($nocull). SURFDRAW_TRANS comes from texinfo SURF_TRANS 0x10 or IsTranslucent. Nothing recomputes NOCULL per frame. |
| F4 | established | confirmed | Displacements have no CPU plane or backface test. They are drawn whenever their leaf is visited and passes the frustum, with only GPU winding culling, which $nocull disables. |
| F5 | established | confirmed | modelorg, the eye used by the F1 and F2 tests, is the origin of the view whose world list is being built. |
| F6 | established | confirmed | PVS marking ORs the PVS rows of up to 32 vis origins. A cluster of -1 (eye in solid or outside the world), r_novis or forcenovis marks everything. r_lockpvs freezes the marks, and an unchanged cluster set skips re-marking. |
| F7 | partly | confirmed | Node frustum boxes are the BSP's short mins/maxs converted to float, with no padding. Subtrees under nodes with halfdiag <= 50 (contents -2) and children within 5 of the parent's halfdiag (contents -3) are not frustum-culled. |
| F8 | established | confirmed | The main view's SetupVis passes the custom vis origins if any, else the CViewSetup origin, to ViewSetupVisEx. The binary has exactly three ViewSetupVis(Ex) call sites: skybox, SetupVis and intro. |
| F9 | established | confirmed | The 3D skybox marks vis with ViewSetupVis(false, 1, &sky_camera.origin), the fixed point. It restricts the area bits to the sky area, sets zNear 2.0 and zFar 56755.84, and renders from eye = origin/scale + sky origin. |
| F10 | established | confirmed | The water reflection view never calls SetupVis. It reuses the main view's marks and draws from the mirrored camera, with r_visocclusion temporarily 0. |
| F11 | partly | confirmed | The refraction and reflective/refractive glass views do not call SetupVis. |
| F12 | established | confirmed | Shadow-depth views call SetupVis with their own origin. Their world recursion skips the leaf face cull. |
| F13 | partly | confirmed | Monitors (point_camera) render through ViewDrawScene, hence SetupVis, with the camera's origin and FOV. |
| F14 | established | confirmed | At load, m_ActiveVerts = m_AllowedVerts, and tessellation skips inactive vertices. TesselateDisplacement has no caller other than the load. |
| F15 | established | confirmed | The engine recomputes displacement vertices from the base face's 4 points and the dispverts via CCoreDispInfo::Create and GenerateDispSurf, for both render and collision. GenerateDispSurf is unoptimized scalar float32 in source order with no FMA. |
| F16 | partly | confirmed | Displacements are listed in the leaves their collision tree's AABB touches, through one list shared by render and collision. |
| F17 | established | confirmed | Static props are added to the client leaves listed for them in the static prop lump. Props with 0 leaves are not added. |
| F18 | established | confirmed | Detail props are binned by the lump's m_Leaf and drawn when that leaf is in the world list and within cl_detaildist (1200). |
| F19 | established | **not confirmed** | The main view's zNear is VIEW_NEARZ = 7.0. The skybox's zNear is 2.0. |
| F20 | partly | **not confirmed** | The server clamps fov_desired to [75, 90]. The client widens the FOV by aspect ratio. point_camera FOV is mapper-set. |
| F21 | refuted | confirmed | Server transmit always sends entities in the player's sky area (by area match) and sends the rest by IsInPVS from the eye origin plus camera origins. It does not add the sky_camera's PVS. |
| F22 | established | confirmed | Multicast (sounds, temp entities) uses the PVS or PAS row of the origin's cluster. |
| F23 | partly | confirmed | In the static draw path, a face with HAS_PRIMS (bit 15) is drawn from its first primitive's index list (+startVert) as a triangle list, regardless of type or vertCount. Faces without primitives are drawn as fans. |
| F24 | partly | **not confirmed** | Other engine PVS consumers: GetPVSForOrigin and CheckOriginInPVS (server interface), voice and a debug leaf print. The server's UTIL_FindClientInPVS, GetPVSForCluster and CheckBoxInPVS feed AI and sounds. |
| F25 | partly | confirmed | Area and frustum culling only remove leaves from the row. Closed areaportals (H8) can cull a witness while the target stays drawn. |

Not re-checked: F26.

## What was not done

- REA decompilation was unavailable (Ghidra/IDA not configured, Hopper unsupported, Rizin refused with ERR_REA_WINDOWS_NATIVE). All evidence is hand-read capstone disassembly.
- Displacement leaf-list builder (CDispLeafBuilder) not located in engine.dll. 'AABB based' is from the leak only.
- Leaf (as opposed to node) frustum box loading not disassembled.
- Refraction and reflective/refractive glass view functions not disassembled. Supported only by source and the exhaustive ViewSetupVis(Ex) vcall scan.
- DrawOneMonitor not located by address. Monitor behaviour is from source.
- Detail prop m_Leaf read not disassembled. Source plus VPROF strings only.
- Dynamic primitive path and mat_forcedynamic: leak only. The bit-11 primitive selector in Shader_DrawChainsStatic is unexplained.
- Not followed in the binary: what dynamic lights, the shadow manager, voice, server NPC code and GetPVSForOrigin do with rows.
- Closed-areaportal behaviour (refute_exact-checker H8) and the R_SetupAreaBits flood not examined.
- Rasterizer watertightness (E6) not checkable from these binaries.
- Material proxies that change translucency at run time: effect on the opaque pass not examined.
- 32-bit engine.dll and the 2017 sourcetest client.dll identified only, not analysed.

The verifier pass closed some of these: the displacement leaf-list builder (F16), the leaf frustum boxes (F7), the refraction and glass views (F11) and DrawOneMonitor (F13) were found and disassembled.

## Per fact

### F1 (not confirmed)

Statement: Leaf (detail) faces get a CPU backface cull: a face is skipped when float32 (ny*oy + nx*ox) + nz*oz - dist < -0.01, and drawn when >= -0.01 or NaN. Faces with SURFDRAW_NOCULL (0x200) skip the test.

Effect on the design, as the audit saw it: E2 confirmed, epsilon included. The prover needs a float32 rounding margin on top of the 0.01, and H5's fix (every vertex of S and M at least 0.01 in front, in interval arithmetic) should include that slack.

**Correction.** The core claim holds; the NaN clause is wrong. In the normal-view walker (R_RecursiveWorldNode 0x1800e0580, which calls R_DrawLeaf 0x1800df950 at 0x1800e0732), a detail face that has not yet been visited in this list is drawn when flags & 0x200 (the IsTwoSided/$nocull flag). Otherwise d = float32 ((ny*oy + nx*ox) + nz*oz) - dist, and the face is drawn only if d >= -0.01f. Both d < -0.01f and NaN skip the face: `comiss xmm2,xmm6; jb skip` sets CF=1 when the comparison is unordered. Scope caveat: the world-list dispatcher also calls a second walker, 0x1800e0770 (picked by a stack bool, shadow-depth per the audit). Its own leaf loop (0x1800e08e0..0x1800e0956) passes every leaf face with flags & 0x24 == 0 to 0x1800d10c0 with no plane test, so on that path faces are drawn from both sides.

**Verifier's evidence.** engine.dll x64 (5,211,744 bytes, sha256 adba182f...c5a6). The REA decompilers were unavailable: Ghidra and IDA are not configured, and Rizin failed with ERR_REA_WINDOWS_NATIVE. I disassembled with my own capstone/pefile scripts in a192/v0/. No decompiler output was used.

What I checked in R_DrawLeaf 0x1800df950:
- Loop 1 (0x1800df9f0..0x1800dfa26) only sets bits in the bitset at [list+0x580].
- The detail loop starts at 0x1800dfa41. It sets the visited bit and skips the face if the bit was already set (0x1800dfa9d).
- 0x1800dfaa2 `test dword [surf],0x200; jne draw`.
- Plane pointer = qword [surf+4]. xmm2 = [0x180596d54]*n.y, plus [0x180596d50]*n.x, plus [0x180596d58]*n.z, minus [plane+0xc]. The rip-relative targets are computed from 0x1800dfaaf/ab7/abf.
- xmm6 = movss [0x18038da88]. Bytes at that RVA: 0a d7 23 bc = 0xBC23D70A = -0.01f.
- 0x1800dfae2 `comiss xmm2,xmm6`, then 0x1800dfae5 `jb` to the skip path, otherwise `call 0x1800dfb30`.

Who calls it:
- The rel32 scan finds only one call to 0x1800df950, at 0x1800e0732, in R_RecursiveWorldNode's leaf branch.
- The rva32 copies at 0x18043467c and 0x1804346b4 are chained UNWIND_INFO entries (plus one .pdata entry). No abs64 pointer to the function exists anywhere in the image.
- R_RecursiveWorldNode is called only from itself (0x1800e0696) and from the dispatcher at 0x1800df0f5. Next to that call, the dispatcher's other branches call 0x1800e0770 (0x1800df0e3, when r14b=[rsp+0xa0] is set) and 0x1800e0980 (0x1800df10d, when byte [0x18069a9d8] is set).
- R_RecursiveWorldNode uses the same eye globals, 0x180596d50/54/58.

Where 0x200 comes from:
- At 0x1800fa484 the code clears flags with `and [surf],0xffffaddf`.
- 0x1800fa4d0 calls vtbl+0x108 (index 33). 0x1800fa4da `or [surf],0x200`.
- Index 33 is IsTwoSided in the on-disk E:/GitHub/source-extreme-mapping-tools/src/public/materialsystem/imaterial.h.
- SURFDRAW_NOCULL and BACKFACE_EPSILON are not defined anywhere under src (grep found nothing). The meaning of 0x200 therefore rests on the binary.

Not examined: the full 0x1800e0980 walker, and 0x1800db730.

Notes appended to (scratch) verify_0.md.

### F2 (confirmed)

Statement: Node faces are drawn only when the eye is on the face's side of the node plane: side = (dot < 0), dot = modelorg[type] - dist for axial planes, else the float dot. dot >= 0 counts as front. There is no epsilon and no NOCULL exception. UNDERWATER (0x20000) faces skip the side test.

Effect on the design, as the audit saw it: Node faces are front-only. A $nocull node face is not drawn from behind (confirms H5 'Related'). UNDERWATER faces are two-sided, which is conservative.

**Correction.** Confirmed for the normal world-list path, with these corrections and limits:
1. A NaN dot counts as back, because comiss sets CF when the compare is unordered.
2. The shadow-depth variant 0x1800e0770 (bShadowDepth=true) has no side test. It draws every node face and leaf face listed by each visited leaf from both sides, skipping only sky and translucent faces (flags & 0x24). So node faces are front-only only outside shadow-depth renders.
3. I did not read the topview debug variant 0x1800e0980.
4. Open lead: DrawIdentityBrushModel (VEngineRenderView014 slot 1 -> 0x1800df810) adds every surface of a model with no cull. F2 holds globally only if the client never passes the world model to it; I did not examine client.dll.
5. The axial shortcut modelorg[type] - dist ignores the sign of the normal, so it is right only when the node plane's normal is +1 on that axis. Our VBSP guarantees this (src/utils/vbsp/map.cpp:235-243 puts the positive axial plane first; brushbsp.cpp:1394 uses planenum & ~1).
6. A face also has to have been marked by a visited leaf in the eye-side subtree before the node loop runs. This can only remove faces.

**Verifier's evidence.** This rests on disassembly only. REA opened E:/Steam/steamapps/common/Source SDK Base 2013 Multiplayer/bin/x64/engine.dll (5,211,744 bytes, sha256 adba182f...), but none of its decompiler providers was available, so I used capstone and pefile. The helper scripts are in (scratch) v1/.

What R_RecursiveWorldNode at 0x1800e0580 does:
- **Solid leaves:** `cmp [node],1 / je ret` at 0x1800e058f, and again in the tail loop at 0x1800e071c.
- **Visframe:** `cmp [node+4],[0x180775394] / jne ret` at 0x1800e05d0. That address is in .data.
- **Axial planes:** a type byte at [plane+0x10] of 2 or less (unsigned compare) gives dot = [0x180596d50 + type*4] - [plane+0xc].
- **Other planes:** dot = (ny*oy + nx*ox) + nz*oz - dist, in scalar SSE with no FMA. 0x180596d50 is written from the view origin at the top of R_BuildWorldLists (0x1800def9a).
- **Side test:** `comiss dot, 0 / setb` at 0x1800e0687. There is no epsilon, and dot >= 0 is front.
- **Face loop (0x1800e06d0):**
  - the face's bit must be set in [ctx+0x580] (R_DrawLeaf 0x1800df9cf ORs in the node-face bits);
  - then `bt flags,0x11 / jb draw` skips the side test;
  - otherwise it needs `(flags>>6)&1 == side`;
  - drawing goes through R_DrawSurface 0x1800dfb30, which only drops or routes faces;
  - there is no test of 0x200 (NOCULL).

What the flag bits mean, read from the binary:
- **0x40:** set from dface_t.side (`cmp byte [dface+2] / or 0x40` at 0x180101bad in the face loader). src/public/bspfile.h:694 on disk describes that field as "faces opposite to the node's plane direction".
- **0x20000:** set at 0x1800fe563 when the leaf's water data id is not -1 (otherwise 0x40000), so the UNDERWATER name holds.

The function is on the main-view path:
- Its only callers are itself and 0x1800df0f5, inside R_BuildWorldLists 0x1800def30.
- R_BuildWorldLists picks the topview variant 0x1800e0980 when DrawTopView's byte (0x18069a9d8) is set, the no-cull variant 0x1800e0770 when bShadowDepth is true, and 0x1800e0580 otherwise.
- R_BuildWorldLists is called only from 0x1800d5180, which is slot 7 of g_pRender's vtable (0x180470448 -> object 0x180698e30, vtable 0x18038d040).
- That slot is reached from the exported VEngineRenderView014 vtable 0x1803932e0, slot 12 (0x18012e680). Slot 12 is BuildWorldLists by the declaration order in src/public/ivrenderview.h on disk.

All of this is written up in (scratch) verify_1.md.

### F3 (confirmed)

Statement: SURFDRAW_NOCULL is set once at map load from IMaterial::IsTwoSided ($nocull). SURFDRAW_TRANS comes from texinfo SURF_TRANS 0x10 or IsTranslucent. Nothing recomputes NOCULL per frame.

Effect on the design, as the audit saw it: $nocull affects only leaf faces. Proxies cannot toggle the cull at run time.

**Correction.** "Set once at map load" needs one correction. CModelLoader::RecomputeSurfaceFlags (0x1800fa3e0; 0x1800fa410 is a chained chunk of it) runs at map load from Map_LoadModel (0x180100a80). It also runs again from RestoreMaterialSystemObjects: 0x1800f7b50 calls 0x1800d92e0, which makes the call at 0x1800d9370. That path is taken when the material system restores after a vertex-format change or when GetNumSortIDs()==0 (device reset, material reload, video mode change). Each run clears the bits and recomputes them from the material's current state. Neither path runs per frame. So the rest of the claim holds: a proxy that flips $nocull at run time does not change the CPU-side NOCULL bit until the next restore.

**Verifier's evidence.** Tools: REA open_binary worked on SDK2013MP bin/x64/engine.dll (sha256 adba182f...c5a6), but procedure_assembly returned provider_unavailable (Ghidra, IDA and Kuna are not configured). I disassembled with capstone and pefile using my own scripts in (scratch) v2/, not the audit's tools.

The function. The chunk 0x1800fa410-0x1800fa68f belongs to 0x1800fa3e0 and loops over submodels and their surfaces (64-byte records at [world+0xe8]). It does the following:
- 0x1800fa484 `and dword [rbx],0xffffaddf` clears bits 0x5220.
- 0x1800fa4d0 `call [rax+0x108]`, then `test al,al; je`, then 0x1800fa4da `or dword [rbx],0x200`. The bit is set only if the call returns true.
- 0x1800fa4e0 `test byte [texinfo+0x48],0x10; jne`, otherwise `call [rax+0x88]; jne`. Either path reaches 0x1800fa502 `or dword [rbx],0x20`, which also sets model flag 2.
- vfunc +0xa8 sets model flag 1 and vfunc +0xc0(false) sets model flag 0x10.

Offsets and constants. I counted the vtable indices from the on-disk header src/public/materialsystem/imaterial.h: 17 is IsTranslucent (0x88), 21 HasProxy (0xa8), 24 NeedsPowerOfTwoFrameBufferTexture (0xc0), 30 GetMaterialVarFlag (0xf0), 33 IsTwoSided (0x108). SURF_TRANS is 0x0010 (src/public/bspflags.h:84).

IsTwoSided is $nocull. In materialsystem.dll, the vtable of RTTI class .?AVCMaterial@@ is at 0x1800b3ec0. Its slot 33 (0x1800084a0) tail-jumps to GetMaterialVarFlag (slot 30, 0x180006f50) with edx=0x2000, which is MATERIAL_VAR_NOCULL (1<<13, imaterial.h:369).

Callers:
- 0x1800fa3e0 has no direct calls. Its only reference is slot 20 of the vtable at 0x1803906f8, whose RTTI names .?AVCModelLoader@@.
- Slot 20 (offset 0xa0) is called at 0x180100a80 on `this`, right after the log string "  RecomputeSurfaceFlags" (0x180391720): this is Map_LoadModel.
- It is also called at 0x1800d9370 through the global modelloader pointer (0x180470748, which points to the object at 0x180470b30) with host_state.worldmodel. That is inside 0x1800d92e0, whose only caller is 0x1800f7bc9 in RestoreMaterialSystemObjects (0x1800f7b50). The function next to it prints "mat_debugalttab: ShutdownDebugMaterials".

Search for other writers of 0x200 (refutation attempt). I did a linear sweep of the whole .text (932k instructions) for every memory or/and/xor/bts/btr touching bit 0x200. Apart from 0x1800fa484 and 0x1800fa4da, the only hits are:
- 0x1802a5be0: a parser that maps the letters F/O/P/S to flags, not surface data;
- 0x18034c7e3 `btr [rbx],9`: C runtime floating-point code;
- 0x180256203: initialisation of an unrelated object.

The constant 0xffffaddf occurs once in the image. The sweep cannot see a writer that builds the flags in a register and stores them with `mov`; the audit's search has the same blind spot.

Notes are appended to (scratch) verify_2.md.

### F4 (confirmed)

Statement: Displacements have no CPU plane or backface test. They are drawn whenever their leaf is visited and passes the frustum, with only GPU winding culling, which $nocull disables.

Effect on the design, as the audit saw it: Resolves H10. A displacement used as a front-crossed opaque surface is sound under winding alone.

**Correction.** Three corrections to the statement:

1. "Passes the frustum" is two tests: the leaf's node frustum cull in the world walk, and a second per-displacement R_CullBox on the displacement's own stored bbox (disp+0x10 and disp+0x1c, called from 0x1800c0f10). I did not check whether that bbox bounds all of the drawn, m_AllowedVerts geometry.

2. The clause "only GPU winding culling, which $nocull disables" is not established from engine.dll. The cull mode is set by the material and shader (materialsystem/shaderapi), and I found no cull-mode call in the displacement draw path.

3. A displacement in a visited leaf is also silently not drawn in these cases:
- it has no mesh;
- its index count [disp+0x28] is 0;
- the group mesh's prim-list capacity is reached (how that capacity is set was not checked);
- r_DrawDisp is 0, or r_drawleaf is in use (both cheats);
- a debug draw mode is on.

Residual dependency: the visited bit is shared with R_DrawLeaf's face loops, so a displacement's parent surface that also appeared in a leaf face list would be drawn through R_DrawSurface, under the F1 backface test. The repo's VBSP never does that: tree and detail faces are made with dispinfo -1 (faces.cpp:2138, detail.cpp:451), leaf faces come only from those (writebsp.cpp:176-190), and displacement faces are emitted separately (writebsp.cpp:861-867). Stock VBSP was not checked.

Status: established for the CPU side; partly for the GPU/$nocull clause.

**Verifier's evidence.** Checked in engine.dll x64 (sha256 adba182f..., matches the audit). REA had no working decompiler on this host: ghidra, ida and kuna are not configured, hopper does not run on win32, and rizin failed with ERR_REA_WINDOWS_NATIVE. So the evidence comes from llvm-objdump disassembly plus two pefile scanners (calls.py finds call targets, riprefs.py finds RIP-relative references), all in scratchpad/a192/v3f4.

(1) The cited function 0x1800db730-0x1800db89d reproduces exactly:
- count is word [leaf+0x4e], first index is word [leaf+0x4c];
- the u16 index list is [wb+0x1b0], where wb is the global at 0x180752638;
- the disp array is [wb+0xd0], read through 0x1800c6150 (stride 0x310); vcall +0x28 gives the parent surface;
- the visited bitset is at renderlist+0x580, indexed by (surf-[wb+0xe8])>>6, test-and-set;
- `test al,0x20` (TRANS) branches: translucent goes to renderlist+0x330, opaque to renderlist+0x120, both through 0x1800d10c0;
- there is no float instruction and no plane load anywhere in the function.

(2) It is on the main path. Callers found by the rel32 scan:
- 0x1800df9a6 in R_DrawLeaf 0x1800df950, which is called from R_RecursiveWorldNode at 0x1800e0732. It runs before the drawworld check and before the F1 face loop; the only gate is the r_drawleaf cheat.
- 0x1800dfc49 (topview variant) and 0x1800e08b2 (shadow-depth recursion).

(3) Downstream, not in the audit's evidence; this is where a cull could have hidden:
- Shader_DrawDispChain 0x1800e3a10 (VPROF string referenced at 0x1800e3a3d) is called with rdx=renderlist+0x120 from 0x1800e5f35 and 0x1800e6369, so it consumes exactly the opaque disp list.
- It calls DispInfo_RenderListWorld 0x1800c6170. That returns at once when r_DrawDisp is 0 (ConVar object 0x180745420, value read through the parent pointer 0x180745458 at +0x58).
- Each displacement then goes through 0x1800c0f10. The only gates there are: mesh [disp+0x30] is null; R_CullBox 0x180278f40 on the displacement's own bbox (disp+0x10 and disp+0x1c) against six cplane_t planes at 0x18069a0f0 (the same frustum R_RecursiveWorldNode uses: refs at 0x1800e0608 and 0x1800e07f6); then it is appended to the prim list if [disp+0x28] is nonzero and the list's capacity [mesh+0x58] is not reached. The only float code is in the debug-overlay branches.
- The draw function 0x1800c5dd0 has no comiss or ucomiss.

So no plane, backface or eye-side test exists on the CPU between the leaf visit and the draw. Notes are in scratchpad/a192/verify_3.md.

### F5 (confirmed)

Statement: modelorg, the eye used by the F1 and F2 tests, is the origin of the view whose world list is being built.

Effect on the design, as the audit saw it: The cull uses the rendering camera (the mirrored camera, the scaled sky eye), not the vis origin.

**Correction.** R_BuildWorldLists starts at 0x1800def30. 0x1800def88 is only a chained-unwind .pdata fragment of it. "The view origin" means the origin field at offset 0x40 of the top entry of CRender's view stack, which is the view most recently pushed with Push3DView. Making the view being built the pushed one is the client's job; the SDK client source on disk does this. 0x18069a828 is the m_pParent field (+0x38) of the r_frustumcullworld ConVar object at 0x18069a7f0. The value tested is the int at parent+0x58. Scope note outside F5: the client's world-list cache (r_worldlistcache, default 1) has no bShadowDepth in its key. A shadow-depth view and a normal view with identical setup fields could therefore share one list. modelorg is still the same in that case.

**Verifier's evidence.** Checked in E:/Steam/steamapps/common/Source SDK Base 2013 Multiplayer/bin/x64/engine.dll (5,211,744 bytes, PE timestamp 0x67b40fc5, no version resource). REA had no decompiler available (provider_unavailable), so I disassembled with my own capstone and pefile scripts in a192/v4/.

1. modelorg is copied from the view origin. At 0x1800def81 the function loads rcx=[0x180470448], a pointer to the renderer object 0x180698e30, and calls vtable+0x48. That slot is 0x1800d8f60, which returns [this+0xe8]+(count[this+0xf8]-1)*0x18c+0x40. The function then stores the returned float[3] at 0x180596d50, 0x180596d54 and 0x180596d58.

2. Offset 0x40 is CViewSetup::origin. src/public/view_shared.h on disk places origin at 0x40. Push3DView (vtable slot 0xb8, 0x1800d7420) copies the caller's view into a new 0x18c-byte stack entry. It then uses +0x6c as aspect ratio, +0x10/+0x18 as width/height and +0x58/+0x5c as zNear/zFar, which matches the header layout.

3. The F1 and F2 tests are reached only through this function. The R_BuildWorldLists wrapper is CRender slot 0x38 (0x1800d5180), and the only calls to it are at 0x1800d51d7 and 0x1800d5202. R_DrawLeaf (0x1800df950, the F1 read at 0x1800dfaaf) has one caller, 0x1800e0732 inside 0x1800e0580. 0x1800e0580 holds the F2 node side test and node face loop. It is called only from 0x1800df0f5 and from itself.

4. Nothing on that path writes modelorg. The only RIP-relative writers are 0x1800def30, 0x1800d98c0 and 0x1800d9d30. The last two are the brush-model save/transform pair, called only from 0x1800df350 and 0x1800df5d0, which are not on the world recursion. Code that takes &modelorg only reads it: 0x180119860 and 0x18011a990 copy it into locals at entry, and 0x1800dab30 does an axial read.

5. Branch selection. r14b is the 5th argument, bShadowDepth. Non-zero selects 0x1800e0770 and zero selects 0x1800e0580. When byte 0x18069a9d8 is set, the topview recursion 0x1800e0980 runs instead and reads no modelorg. That byte is written only by 0x1800dfc20, reached through IVRenderView::DrawTopView. The SDK client never calls it (commented out at view.cpp:1038).

6. r_frustumcullworld. The ConVar is constructed at 0x1800067b0, named "r_frustumcullworld" with default "1". A non-zero value gives clip flags 0xF. Zero gives 0x80000000, which both recursions test at 0x1800e05e0 and 0x1800e07cf to skip R_CullNode, so 0 does suppress frustum culling.

7. R_SetupAreaBits 0x180113f00 is a function start and is called at 0x1800df0ae.

Notes are in (scratch) verify_4.md.

### F6 (confirmed)

Statement: PVS marking ORs the PVS rows of up to 32 vis origins. A cluster of -1 (eye in solid or outside the world), r_novis or forcenovis marks everything. r_lockpvs freezes the marks, and an unchanged cluster set skips re-marking.

Effect on the design, as the audit saw it: A view in solid draws everything. r_novis and r_lockpvs are cheats and out of scope.

**Correction.** The claim holds, with four refinements. (1) Map_VisSetup starts at 0x1801c90e0, not 0x1801c90e8. (2) Re-marking is skipped only when the sorted cluster list matches, the count matches the old count at 0x1807754c4, and forcenovis is 0. A skip does not increment r_visframecount (0x180775394), so the previous marks stay in force. (3) PVS rows are not ORed straight into leaf marks. The OR goes into rgCurrentVis, and leaf marking then goes through a cache of up to 8 entries keyed by the sorted cluster list. On a hit, 0x1801c9670 replays the stored leaf and node indices. On a miss, 0x1801c92e0 marks each leaf whose cluster is not -1 and whose bit is set, plus its parent chain. Because the key is exactly the cluster list, the marked set is the same either way. (4) CM_Vis returns an all-ones row when the map has no vis data, when the cluster is greater than numclusters, or when it is below -1. A cluster of -1 gives a zero row, but Map_VisMark has already sent -1 down the mark-everything path before calling CM_Vis. Edge cases outside the claim: CM_Vis accepts cluster == numclusters (jg, an off-by-one), and a count of 0 is not clamped from below, so it would read a stale cluster[0].

**Verifier's evidence.** The REA analysis calls returned provider_unavailable (open_binary worked; no decompiler is configured). The evidence is my own capstone and pefile disassembly of SDK 2013 MP bin/x64/engine.dll (sha256 adba182f...c5a6), made with scripts under a192/v5/. Map_VisSetup 0x1801c90e0: 0x1801c90ed mov eax,0x20 / cmp edx,eax / 0x1801c9102 cmovg clamps the count to 32. It then calls 0x180169d80 (point to leaf), 0x180169a20 (leaf flags: test al,5 for sky, al,2 for radial; the values match bspfile.h:777-780 on disk) and 0x1801699a0 (cluster is movsx word [leaf+4], so it can be -1), and ends with jmp 0x1801c8c00 at 0x1801c91ec. The only reference to Map_VisSetup is the jmp at 0x1800d8fc7 in 0x1800d8fb0. That function is slot +0xe0 of the vtable at 0x18038d040, whose RTTI is .?AVCRender@@, and slot 2 (0x1800d8f80, ViewSetupVis) calls [vtbl+0xe0]. Map_VisMark has no reference except that tail jump, and neither function has an absolute pointer in the image. Map_VisMark 0x1801c8c00: cmp [[0x180775468]+0x58],0 / jne ret. The ConVar at 0x180775430 is built at 0x1800104b4 as "r_lockpvs", flags 0x4000 (FCVAR_CHEAT, iconvar.h:51), and its constructor sets parent=this at +0x38. Next comes an insertion sort, then a compare loop against oldcluster gated by dil and the old count, then inc r_visframecount. A cluster of -1 sets a flag. [[0x1807753d8]+0x58] is r_novis (built at 0x1800104f4, flags 0x4000), and r_novis, forcenovis or that -1 flag jumps to 0x1801c9063, which marks every leaf (stride 0x50) and every node (stride 0x60). Otherwise: CM_Vis(0x180775748, 0x2000, cluster[0], 0 = DVIS_PVS, bspfile.h:888), then CM_Vis into a stack buffer for clusters 1..n-1, ORed into 0x180775748 (orps / or dword) over (numclusters+31)/32 dwords. CM_Vis 0x18016b170: -1 gives memset 0, out of range or no vis data gives memset 0xFF, otherwise it decodes the zero-run RLE from bitofs[cluster][type]. The only rip references to the two ConVar parents are 0x1801c8c12 and 0x1801c8d27, so nothing else tests them. Not checked: what each view passes in (F8-F13), and BuildWorldLists' use of visframe. Notes are appended to (scratch) verify_5.md.

### F7 (confirmed)

Statement: Node frustum boxes are the BSP's short mins/maxs converted to float, with no padding. Subtrees under nodes with halfdiag <= 50 (contents -2) and children within 5 of the parent's halfdiag (contents -3) are not frustum-culled.

Effect on the design, as the audit saw it: R9 confirmed. A face outside its leaf's stored box can be frustum-culled, so the prover must not rely on such a face being drawn.

**Correction.** Confirmed in substance, and the leaf part is now established too. The wording needs these fixes:
(1) Leaf boxes are built the same way as node boxes, from the BSP's shorts with no padding. The v1 leaf loader is 0x180102830 and the v0 loader is 0x180102560; both multiply by 0.5 from 0x18035c4b4 and write the center and half-diagonal at +0x20/+0x30, which is where R_CullNode reads them.
(2) "Subtrees under nodes with halfdiag <= 50 are not culled" is too broad:
   - the test needs all three half-diagonal components <= 50;
   - the small node itself keeps contents -1 and is still culled;
   - its node children and every node below them get -2;
   - a leaf that is a direct child of the small node is not marked and is still frustum-culled;
   - only the leaves below a -2 node escape, because clipFlags becomes 0x80000000 there and is passed down.
(3) -3 is not limited to children. The recursion at 0x1800fd360 marks every node descendant that stays strictly within 5 of the original ancestor's half-diagonal on each axis, and stops at the first that is not. It skips culling at that node only; nothing is passed down. Only parents that are not small and still have contents -1 start such a chain.
(4) Not in the claim: the cvar r_frustumcullworld (default "1") controls the starting clipFlags. When it is 0 the start value is 0x80000000 and the world is not frustum-culled at all.
(5) Not in the claim (bears on F25): R_CullNode does not always test against g_Frustum. When the byte at 0x1806a1c10 is 0 and the node's area is > 0, a node in an area that is not visible is culled outright. Otherwise the test switches to a per-area frustum (base pointer at 0x1806a1730) and clipFlags is forced to 0x8000000f.
(6) "No padding" is an engine fact only. Whether the BSP's boxes enclose everything drawn from a node or leaf depends on the compiler and was not checked. I did not scan the whole binary for code that rewrites the boxes after load.

**Verifier's evidence.** REA could open engine.dll (x64, 5,211,744 bytes, sha256 adba182f…c5a6) but had no deep provider on this host: Ghidra and IDA are not configured, and Hopper is not supported on Windows. So I disassembled with capstone and pefile, and took function bounds from the PE .pdata, following chained entries by hand.

Node boxes:
- 0x1801030a1 and 0x1801033b0 are chained pieces of one function, 0x180102fc0. That function loads lump 5 (LUMP_NODES), requires the size to be a multiple of 32, and allocates 0x60 bytes per node. It is called from the map loader 0x1800ffc40 at 0x180100536, after the leaf loader call at 0x180100512.
- The node loop at 0x180103100 sign-extends the short mins/maxs, converts them to float, multiplies (min+max) by the 0.5 vector at 0x180391c00 (nothing else references that address), stores the center at +0x20 and max minus center at +0x30, and sets contents to -1.

Small-node pass at 0x1801033b0:
- 50.0f is at 0x18035bbc4 (bytes 00004842) and 5.0f at 0x180373c50 (bytes 0000a040), both confirmed from the RIP displacements.
- When all three half-diagonal components are <= 50, each node child gets -2, and 0x180100b40 then marks every node below it -2.
- Otherwise a child gets -3 when the parent's half-diagonal minus the child's is < 5 on every axis. 0x1800fd360 then recurses with the ancestor's half-diagonal passed down unchanged.

R_RecursiveWorldNode at 0x1800e0580 (its only caller is R_BuildWorldLists, at 0x1800df0f5):
- a node with clipFlags 0x80000000 is not culled;
- a node or leaf with contents >= -1, and clipFlags not 0 or area > 0, is passed to R_CullNode at 0x1801138d0 with g_Frustum at 0x18069a0f0;
- a -2 node sets clipFlags to 0x80000000 and passes it down;
- a -3 node just falls through, with no cull at that node.

R_CullNode, plane test at 0x180113940: a node is culled when center·n - dist + |n|·half < 0 (strict).

The cvar: the ConVar is built at 0x1800067b0, its name string is at 0x18038d5c8 and its default "1" at 0x18035d7a4; R_BuildWorldLists reads its value through 0x18069a828.

Notes are appended to (scratch) verify_6.md, and the scripts are in (scratch) v6/.

### F8 (confirmed)

Statement: The main view's SetupVis passes the custom vis origins if any, else the CViewSetup origin, to ViewSetupVisEx. The binary has exactly three ViewSetupVis(Ex) call sites: skybox, SetupVis and intro.

Effect on the design, as the audit saw it: E5's 'own origin' rule holds for the main, intro and shadow views only.

**Correction.** Two refinements; neither changes the verdict.
1. The intro site 0x1801ca5be is not its own vis call: it is an inlined copy of SetupVis. The intro function contains the VPROF "CViewRender::SetupVis" string itself, at 0x1801ca524. The origin it passes is a local copy of the view whose origin and angles are replaced by the intro data's m_vecCameraView and its angles (r13+4 and r13+0x10).
2. "Exactly three sites" holds for client.dll calls through its render global only. Calls engine.dll makes to its own vis setup were not checked, and neither was any other DLL.

**Verifier's evidence.** The REA tools could not disassemble: open_binary worked and the hash matched, but procedure_assembly returned provider_unavailable (Ghidra and IDA not configured, Kuna does not take PE files). Everything below comes from llvm-objdump 22.1.2 and my own capstone/pefile scripts in scratchpad/a192/v7 (scan*.py, ctx.py, eng.py), run on HL2DM hl2mp/bin/x64/client.dll (6,420,120 bytes, sha 1c195581..., the same file the audit used).

SetupVis at 0x1801c9b00:
- VPROF string "CViewRender::SetupVis" at 0x180432080, line 0x76a.
- r9 (pCustomVisibility) is tested at 0x1801c9ba4 (pointer null?) and 0x1801c9bac (count zero?).
- If both pass: count = [r9], origins = r9+4. Otherwise: count = 1, origins = view+0x40 (0x1801c9be6/bea).
- Both paths end in the single call at 0x1801c9bff, call [[[0x1805a9bf0]]+0x150]. edx = this->vfunc+0x130 (ShouldForceNoVis), visFlags pointer at [rsp+0x20].

The render global and the slot numbers:
- 0x1805a9bf0 is written only at 0x1800d1c80, from the factory lookup of "VEngineRenderView014".
- +0x150 is ViewSetupVisEx: it is slot 42 of the on-disk src/public/ivrenderview.h once MSVC groups the two Push3DView overloads together.
- engine.dll agrees: in the VEngineRenderView014 vtable at 0x1803932e0, slot 21 (0x18012e740) and slot 42 (0x18012e750) are adjacent forwarders to the same renderer object, at +0x10 and +0xe0.
- View origin at +0x40: ViewDrawScene passes view+0x40 and view+0x4c (angles) to SetupCurrentView.

Callers of 0x1801c9b00: exactly three direct calls, and no data pointers to it.
- 0x1801ca1d0 in ViewDrawScene 0x1801ca0b0: its 9th argument, pCustomVisibility, goes in as r9.
- 0x1801bf859 in CShadowDepthView::Draw 0x1801bf770: r9 = 0.
- 0x1801ca706 in the intro 0x1801ca340: r9 = 0.

Exhaustive site check, over all pdata ranges plus the non-padding gaps:
- Every load of the render global was followed to the vtable slot it calls; I checked the 16 the script could not match by hand. Every indirect call or jmp at +0xa8 or +0x150 (646 of them, 7 jmps) was traced back to its object by dataflow.
- Only 0x1801c14c1 (+0xa8, skybox: edx 0, count 1, sky3d+0xc), 0x1801c9bff and 0x1801ca5be (+0x150) go through render.
- The render pointer is never stored or passed anywhere else.
- The other heuristic hits are VPROF-exit function-pointer calls through [0x1803ad508] or other interfaces.

Full notes: (scratch) verify_7.md

### F9 (confirmed)

Statement: The 3D skybox marks vis with ViewSetupVis(false, 1, &sky_camera.origin), the fixed point. It restricts the area bits to the sky area, sets zNear 2.0 and zFar 56755.84, and renders from eye = origin/scale + sky origin.

Effect on the design, as the audit saw it: Confirms refute_exact-checker H2 for the client. Exclude the sky_camera cluster or area from drops, or give it the whole reachable skybox volume as P_A. Near 2 is not covered by E4.

**Correction.** The statement holds, with one detail to add. The 1/scale step runs only when sky3d->scale > 0: at 0x1801c142d, `test ecx,ecx; jle` skips it. With scale <= 0 the eye is view origin + sky origin, with no division. Also, 0x1801c13aa is a chained .pdata fragment. The function (CSkyboxView::DrawInternal) starts at 0x1801c1390 and ends at 0x1801c1679.

**Verifier's evidence.** Binary: HL2DM hl2mp/bin/x64/client.dll, sha256 1c195581...7d0f. REA opened it but could not decompile (provider_unavailable: no Ghidra or IDA configured). The evidence below is my own capstone/pefile disassembly, written with my own scripts in scratchpad/a192/v8, not the audit's helpers. Slot numbers and layouts come from the SDK 2013 tree on disk (E:/GitHub/source-sdk-2013 @11a677c3: ivrenderview.h, view_shared.h, playernet_vars.h).

Function and caller:
- The .pdata chain leads from 0x1801c13aa back to the primary entry at 0x1801c1390.
- The only reference anywhere in the image is a call at 0x1801c00fa, with edx=1 (VIEW_3DSKY) and r8b=1.
- That call is inside 0x1801bffe0, which uses the VPROF string "CViewRender::Draw3dSkyboxworld".
- 0x1801bffe0 is slot 3 of the vtable at 0x180431bd8. Its RTTI name is .?AVCSkyboxView@@, so this is CSkyboxView::Draw.
- m_pSky3dParams (this+0x110) is set at 0x1801c7f6d to localplayer+0x1408, the networked m_skybox3d. It is set only when the area at +0x1420 is not 0xff.

Sub-claims:
- (1) Area bits: render vfunc +0xe8 at 0x1801c13cc is slot 29, GetAreaBits. Only Push3DView is overloaded, so the slots before 37 are not shifted. A 32-byte zeroed stack mask gets one bit set from area [sky3d+0x18] (sar 3 / and 7 / bts). It is installed at 0x1801c1411 and restored at 0x1801c1641.
- (2) zNear/zFar: 0x1801c141b stores 0x40000000 (2.0f) to this+0x68, and 0x1801c1422 stores 0x475db3d7 (56755.83984375f) to this+0x6c. The CViewSetup base is this+0x10 (the same pointer is passed to Push3DView). Per view_shared.h, zNear is at +0x58 and zFar at +0x5c.
- (3) Eye: the reciprocal is 1.0f (from 0x1803b3508) divided by cvtdq2ps of the int scale at [sky3d+8]. It multiplies the origin at this+0x50..0x58. Then 0x1801c147e-0x1801c14b2 add [sky3d+0xc..0x14]. That origin goes to Push3DView (+0x128, at 0x1801c14fd) and to SetupCurrentView (0x1801c9720).
- (4) Vis: 0x1801c14c1 calls render vfunc +0xa8, slot 21, ViewSetupVis(bool, int, const Vector[]). The arguments are edx=0 (xor at 0x1801c147c, not written again before the call), r8d=1, and r9=[this+0x110]+0xc, the fixed sky_camera origin, not the scaled eye. It is the only vis call in the function.

The code matches viewrender.cpp:4869-4957 line for line.

Not checked: the engine side of ViewSetupVis (that is F6).

Notes are in (scratch) verify_8.md.

### F10 (confirmed)

Statement: The water reflection view never calls SetupVis. It reuses the main view's marks and draws from the mirrored camera, with r_visocclusion temporarily 0.

Effect on the design, as the audit saw it: Confirms H3. Bent paths read the main row. Keep pairs for clusters that see reflective water, or stop drops near them.

**Correction.** The core claim holds: the reflection view never calls SetupVis and reuses the current marks. One wording fix. The mirroring is not done by SetupCurrentView(...,3), which gets the main view's own unmirrored origin: CReflectionView::Setup, inlined at 0x1801beda9, is a plain CViewSetup copy (0x1801c93d0). The mirror is AdjustView, vtable slot 4 at 0x1801bda80: it negates angles[0] and angles[2] and sets origin.z = 2*waterHeight - z. DrawSetup calls it first (0x1801c2c17), followed by render->Push3DView (+0x130), so BuildWorldLists still runs under the mirrored camera. Also, "the main view's marks" means the marks of whichever ViewDrawScene contains the water: the player's view normally, but a point_camera monitor view if the water is seen through a monitor.

**Verifier's evidence.** REA could not decompile this PE (no Ghidra, IDA or Kuna configured; Hopper not supported on win32). Everything comes from my own llvm-objdump disassembly of HL2DM hl2mp/bin/x64/client.dll (sha256 1c1955...7d0f, the same file as the audit) and SDK 2013 MP bin/x64/engine.dll. Helper scripts are in scratchpad/a192/v9/. Full notes: (scratch) verify_9.md.

Identity of the function: the RTTI for .?AVCReflectionView@CAboveWaterView@@ (COL 0x1804f0520) gives a vtable at 0x180431d18. Slot 3 of it is 0x1801bf2c0, its only reference. DrawWorldAndEntities 0x1801c4690 builds the owner view and stores this vtable at obj+0x258.

The function's body: save g_CurrentViewID [0x180560ba0]; SetupCurrentView 0x1801c9720(this+0x50, this+0x5c, 3); read the ConVar parent's m_nValue ([0x180628d68]+0x58); SetValue(0) via 0x1802ccaf0 on 0x180628d60; DrawSetup 0x1801c2be0; EnableWorldFog 0x1801c51e0; DrawExecute 0x1801c0f70 with id 3; restore the ConVar; SetupCurrentView with the saved id. The ConVar is constructed at 0x18001aba0 with object 0x180628d30, name "r_visocclusion", default "0", flags 0x4000 (cheat).

No SetupVis on the client: SetupVis 0x1801c9b00 (its body ends in render +0x150 at 0x1801c9bff) has exactly 3 direct callers, at 0x1801bf859, 0x1801ca1d0 and 0x1801ca706. A scan of vtable calls through the render global 0x1805a9bf0 finds only the three ViewSetupVis(Ex) sites the audit lists: 0x1801c14c1, 0x1801c9bff, 0x1801ca5be. The direct-call closure from 0x1801bf2c0 (374 functions, unbounded depth) reaches none of them; neither do the closures from 0x1801bed60 and 0x1801c4690. The +0xa8 call at 0x1801be52c goes through tier0's g_Telemetry (import slot 49 at 0x1803ad508). ViewDrawScene calls SetupVis at 0x1801ca1d0, then DrawWorldAndEntities at 0x1801ca236, which adds the reflection view.

Engine side (not in the audit): BuildWorldLists goes CVRenderView slot 12 (0x18012e680) to CRender slot 7 (0x1800d5180). Map_VisMark 0x1801c8c00 is reached only from Map_VisSetup 0x1801c90e0 (jmp at 0x1801c91ec). Map_VisSetup is reached only from CRender slot 28, 0x1800d8fb0 (jmp at 0x1800d8fc7). That slot is referenced only from the CRender vtable and is called only through the ViewSetupVis(Ex) thunks 0x18012e740 and 0x18012e750. The direct-call closure from 0x1800d5180 (559 functions) reaches no vis-marking code.

Limits: indirect calls are not followed in the closures, and function boundaries are heuristic. That view id 3 means VIEW_REFLECTION comes from memory of the SDK only; viewrender.h is not on this disk.

### F11 (confirmed)

Statement: The refraction and reflective/refractive glass views do not call SetupVis.

Effect on the design, as the audit saw it: Refraction adds no paths beyond straight lines; glass reflection behaves like F10.

**Correction.** The fact holds. I recommend changing the status from "partly" to "established": the views were disassembled and their call closures shown to have no SetupVis, ViewSetupVis(Ex) or vis-marking path, in the client and in the engine.

The evidence the audit gives for it needs two corrections:

(a) The F8 scan the audit calls exhaustive is not. It looks only in code fragments that reference the render global, and only 12 instructions back from each call. The client has 641 indirect calls at +0xa8 or +0x150, and 607 of them are in fragments that never reference the global. F11 should rest on the closure check above, not on that scan.

(b) The "main row" conclusion comes from source order, not from these functions: ViewDrawScene calls SetupVis, then DrawWorldAndEntities creates the water and glass views (viewrender.cpp:1415 and 2678-2687). The views mark nothing themselves; I did not trace that order of calls in the binary.

What the views draw from: the glass reflection view uses the origin mirrored by AdjustView, like F10. The glass refraction view and both water refraction views use the main view's origin.

What is not covered: calls made through other objects' vtables inside the closure (renderables, material system) could not be followed statically. Ruling out a SetupVis reached through them rests on SetupVis having no pointer references and on the three-site scan, which has the fragment limit in (a). The client is HL2DM's and the engine is the SDK's; the HL2DM engine.dll was not analysed.

**Verifier's evidence.** REA could not decompile here: search_strings returned provider_unavailable, because Ghidra and IDA are not configured, Kuna does not accept PE files and Hopper does not run on Windows. I checked by hand instead, with capstone and pefile, using new scripts in a192/v10/.

Binaries: HL2DM hl2mp/bin/x64/client.dll (6,420,120 bytes, sha256 1c195581...7d0f) and SDK Base 2013 MP bin/x64/engine.dll (5,211,744 bytes).

1. Finding the Draw functions. I found each class's vtable from its RTTI and took slot 3, which is Draw by the SDK class layout (viewrender.h:165-200, refcount.h):
- CAboveWaterView::CRefractionView::Draw at 0x1801bf490
- CUnderWaterView::CRefractionView::Draw at 0x1801bf5b0 (it references "WaterRefract" and calls the function that references "_rt_WaterRefraction")
- CReflectiveGlassView::Draw at 0x1801bf3d0
- CRefractiveGlassView::Draw at 0x1801bf6f0
- both glass views call CSimpleWorldView::Draw at 0x1801bfe60
- CReflectionView::Draw at 0x1801bf2c0, the same address the audit gives for F10.

2. What the Draw bodies do. Disassembled, they make the same calls as the source (viewrender.cpp 6048-6060, 6222-6250, 6318-6336, 6387-6397, 5751-5790):
- SetupCurrentView 0x1801c9720 with view id 4
- DrawSetup 0x1801c2be0 with iForceViewLeaf -1
- render +0xf0 (SetFogVolumeState)
- DrawExecute 0x1801c0f70
- the r_visocclusion toggle, in the reflective glass view only.
None of them calls SetupVis.

3. No path to SetupVis in client.dll.
- CViewRender::SetupVis (0x1801c9b00) has only 3 direct callers (0x1801bf770, 0x1801ca0b0, 0x1801ca340). No 64-bit pointer to it exists anywhere, so it cannot be called through a vtable.
- I built the full direct-call closure of the 4 Draw functions: 434 fragments, at unlimited depth, following chained-unwind fragments. It has no call to 0x1801c9b00.
- The closure has 14 indirect calls at +0xa8 or +0x150, and none goes through the render interface:
  - 11 are telemetry calls that read the function pointer from the object itself rather than from a vtable. For 0x1801c98e3 the object comes from tier0!g_Telemetry; the other 10 have the same shape.
  - 2 are in CParticleSystemMgr::DrawRenderCache.
  - 1 is a mesh-builder member call (0x180058efc).
- A scan of the whole client for calls through the render global at 0x1805a9bf0 found the same 3 ViewSetupVis(Ex) sites as the audit: 0x1801c14c1, 0x1801c9bff and 0x1801ca5be. None of them is in the closure.

4. The vtable slots, confirmed in engine.dll. The CVRenderView vtable (0x1803932e0) has ViewSetupVis at +0xa8 and ViewSetupVisEx at +0x150. Both lead to CRender +0xe0 (0x1800d8fb0), which jumps to 0x1801c90e0. MSVC places the two Push3DView overloads next to each other, so ViewSetupVisEx is at +0x150 and not the +0x148 the header's declaration order suggests.

5. The engine does not re-mark vis when these views build their lists.
- 0x1801c90e0, the function that sets the vis marks, has exactly one code reference in .text: the jmp at 0x1800d8fc7. Nothing holds a pointer to it.
- The closure of R_BuildWorldLists (BuildWorldLists thunk -> CRender[7] 0x1800d5180 -> 0x1800def30; 360 fragments) never reaches it. Its only uses of g_EngineRenderer are vfuncs +0x48, +0x58, +0x88, +0x90 and +0xa0, and its one +0xe0 call is on the $fogcolor material variable.

Notes are in (scratch) verify_10.md.

### F12 (confirmed)

Statement: Shadow-depth views call SetupVis with their own origin. Their world recursion skips the leaf face cull.

Effect on the design, as the audit saw it: A wrong drop can remove shadow casters. The straight-line argument covers this from the light's origin, with faces drawn from both sides.

**Correction.** Both halves of the statement hold, but two of the cited items are wrong.
(1) 0x1800db917 is not the cull. It is a .pdata chunk boundary inside 0x1800db8a0, where the instruction is `movaps [rsp+0x1390], xmm6`. The -0.01 constant is loaded at 0x1800db9c9. The tests are `comiss; jae` at 0x1800dba32, 0x1800dba9a, 0x1800dbaff and 0x1800dbb60, plus 0x1800dbd82 in the remainder loop.
(2) That r12d flag is not the world recursion's flag. It is the DepthMode argument of R_DrawBrushModel (passed from 0x1800df381), and it means DepthMode != NORMAL: shadow, SSAO or override. It disables the cull for brush-entity models only. The world recursion 0x1800e0770 has no face plane test at all and needs no flag.
(3) The cull skipped is wider than "the leaf face cull". The shadow-depth recursion also skips the F2 node-face side rule: every marksurface of a visited leaf is listed unless already visited or `flags & 0x24`, whichever side of the face the light is on.
The F12 "Effect" sentence that cites "F1 r12d flag" for the world should be corrected.

**Verifier's evidence.** REA could not decompile: Ghidra, IDA, Hopper and Kuna are all unconfigured, and open_binary is followed by "No app is open". The evidence is my own capstone/pefile disassembly (scripts in a192/v11). Both binaries' sha256 match the audit.
Client.dll, the origin:
- 0x1801bf770 is CShadowDepthView::Draw. Its VPROF string is "CShadowDepthView::Draw", and it is slot 3 of the vtable 0x180431c08 whose RTTI is `.?AVCShadowDepthView@@`.
- At 0x1801bf859 it calls SetupVis 0x1801c9b00 with rdx = this+0x10 (the CViewSetup copied in by Setup 0x1801c93d0) and r9 = 0.
- SetupVis then uses origin = view+0x40 with count 1 (0x1801c9be6) and calls render->vfunc 0x150. In engine.dll that is CVRenderView slot 0x150 (0x18012e750), then CRender slot 0xe0 (0x1800d8fb0), then 0x1801c90e0. That function clamps the count to 32 and calls CM_PointLeafnum on each origin.
- SetupCurrentView 0x1801c9720 gets the same this+0x50 with r8d = 7.
- The origin is the flashlight's. ComputeShadowDepthTextures (0x1800e6289 region) copies FlashlightState m_vecLightOrigin [rax+0..8] to shadowView+0x40, quat to angles, and FOV/near/far to +0x38, +0x58, +0x5c. It then calls UpdateShadowDepthTexture 0x1801c9ef0, which builds the CShadowDepthView. The offsets match the on-disk view_shared.h and imaterialsystem.h.
Engine.dll, the world recursion:
- Draw passes bShadowDepth = 1 through BuildWorldRenderLists 0x1801be200, then render vfunc 0x60, then CRender::BuildWorldLists 0x1800d5180, into R_BuildWorldLists 0x1800def30. That function sets modelorg and calls 0x1800e0770 when the flag is set (0x1800df0e3), 0x1800e0580 otherwise.
- 0x1800e0770 uses the node dot product only to order traversal; both children are visited.
- At a leaf it calls 0x1800e87a0 and the displacement drawer 0x1800db730, then adds every marksurface to 0x1800d10c0 after only a visited-bit check and a `flags & 0x24` check. There is no plane load and no comiss, and it never calls R_DrawLeaf 0x1800df950.
- The -0.01 constant at 0x18038da88 (bytes 0ad723bc) has exactly three code references in the image: 0x1800db9c9 (brush batch), 0x1800dfa4e (R_DrawLeaf) and 0x180122250 (shadow manager). None is on the shadow-depth path.
Not examined: whether DrawWorldLists culls again later on the CPU, the body of SetupCurrentView, and what 0x24 means. Notes: (scratch) verify_11.md

### F13 (confirmed)

Statement: Monitors (point_camera) render through ViewDrawScene, hence SetupVis, with the camera's origin and FOV.

Effect on the design, as the audit saw it: A point_camera is an eye at its own origin. P_A must cover camera positions, and its FOV is unbounded.

**Correction.** Upgrade the client part from partly to established. DrawOneMonitor is client.dll (HL2DM hl2mp/bin/x64, sha256 1c195581...7d0f) at 0x1801c1850. Its body continues through chained-unwind fragments and returns at 0x1801c1cc9. It has one direct caller, 0x1801c7d8c, which is the inlined DrawMonitors loop inside RenderView at 0x1801c7a10. Monitors run only when cl_drawmonitors is nonzero (default "1"), the DX level is at least 70 and RENDERVIEW_SUPPRESSMONITORRENDERING is clear. The camera must also be active and not dormant. The aspect ratio is 1.0f when the byte at cam+0x7a6 (UseScreenAspectRatio) is 0, and 0.0 otherwise. Width and height come from the camera texture, with x=y=0. ViewDrawScene is called with bDrew3dSkybox=0 and SKYBOX_2DSKYBOX_VISIBLE, so a monitor never runs the 3D skybox view. The server part (AddOriginToPVS in PointCameraSetupVisibility, plus the transmit gating) was not checked in server.dll and stays source-only. REA could not decompile: binary_overview returned provider_unavailable, so everything comes from capstone disassembly read by hand.

**Verifier's evidence.** The function was found through the only RIP reference to the string "cameras rendered" (0x1804322f0), at 0x1801c188b. It copies 0xc8 bytes of cameraView into a local at rbp-0x50; sizeof(CViewSetup) is 0xc8 per src/public/view_shared.h. It then writes the fields below.
- Origin, view+0x40: from camera vfunc +0x48. In the C_PointCamera vtable 0x1803e5f58 (found through RTTI), slot 9 is 0x180081dd0, which calls 0x18007f7e0 and returns this+0x308.
- Angles, view+0x4c: from vfunc +0x50, slot 10, 0x180081db0, which returns this+0x314.
- FOV, view+0x38: from 0x1800b1ed0, which is movss [rcx+0x788].
- m_bOrtho = 0 and the projection override = 0; aspect = 0x3f800000 when cam+0x7a6 == 0 (0x1801c1c05 and 0x1801c1c1e).
- x, y, width and height come from the arguments.

Next is Push3DView, render global 0x1805a9bf0, vfunc +0x130, with r8d=3. The slot was identified in engine.dll: CVRenderView slot 0x130 (0x18012ea70) forwards with an added NULL 5th argument. That fits MSVC grouping the overloaded Push3DView, which also puts ViewSetupVisEx at +0x150.

Then the call to ViewDrawScene at 0x1801c1c79, target 0x1801ca0b0 (VPROF "CViewRender::ViewDrawScene"). Arguments: edx=0, r8d=2, r9=&monitorView, nClearFlags 0, viewID 2 (VIEW_MONITOR), bDrawViewModel 0, baseDrawFlags 0, and pCustomVisibility = rdi = 0. edi is zeroed at 0x1801c1934 and not written again before the call.

Inside ViewDrawScene, 0x1801ca1d0 calls SetupVis at 0x1801c9b00 with rdx=view and r9=custom, which is null here. Nothing branches around that call. When custom is null, SetupVis takes 0x1801c9bd0: r9 = view+0x40, r8d = 1, and dl = m_bForceNoVis (vfunc +0x130 = 0x1801ac060, movzx [rcx+0x34c]). It then calls ViewSetupVisEx at 0x1801c9bff through [render+0x150].

Callers: DrawOneMonitor has one direct caller, 0x1801c7d8c, and no pointer or RIP references. ViewDrawScene has two direct callers: 0x1801c1c79 (monitor) and 0x1801c8050 (main view). The monitor loop, inlined in RenderView 0x1801c7a10 (the "CViewRender::DrawMonitors" string is referenced at 0x1801c7cb5), is gated at 0x1801c7bc9-0x1801c7bf7 by three checks: the cl_drawmonitors int (ConVar 0x18062a170) is nonzero, the DX level is at least 0x46, and whatToDraw & 4 is clear. Per camera it skips unless IsActive (0x1800b2040) and not IsDormant.

Full notes: (scratch) verify_12.md. Scripts: (scratch) v12/pe.py and rtti.py.

### F14 (confirmed)

Statement: At load, m_ActiveVerts = m_AllowedVerts, and tessellation skips inactive vertices. TesselateDisplacement has no caller other than the load.

Effect on the design, as the audit saw it: Confirms H1. The prover and the checker must tessellate with the allowed mask and bound the drawn triangles, not the grid cells.

**Correction.** No correction to the claim. Two precisions: (a) at load m_ActiveVerts is first filled by InitializeActiveVerts (0x1800c0270, from 0x1800ca8f1), and then overwritten for every disp by the m_AllowedVerts copy at 0x1800caaf4. (b) When the load runs with bRestoring set, CopyCoreDispData (0x1800c9870) does not refresh CDispInfo+0x1c0, so m_AllowedVerts keeps the value from the first load. The copy and the re-tessellation still run on that path.

**Verifier's evidence.** I checked SDK Base 2013 MP bin/x64/engine.dll (sha256 adba182f..., 5,211,744 bytes). REA opened it and reported the same hash. REA has no decompiler configured on this machine (procedure_pseudo_code returned provider_unavailable), so I read everything as capstone+pefile disassembly using scripts in scratchpad/a192/v13_tools. Each part of the claim reproduced:

(1) 0x1800ca0b0 is the displacement loader. It reads lump 0x1a (LUMP_DISPINFO, bspfile.h:305 on disk), divides by 176 = sizeof(ddispinfo_t), checks against 0x800 = MAX_MAP_DISPINFO and against 0x121 = MAX_DISPVERTS. It has one caller, at 0x1800fa10e.

(2) m_AllowedVerts sits at ddispinfo_t byte 0x88 and is 40 bytes (bspfile.h:656-657; I computed the layout and it ends at 176). The loader copies 10 dwords from [rbx+0x88..0xac] into CCoreDispInfo+0x1fc (0x1800ca803-0x1800ca87a). Then 0x1800c9870 copies 40 bytes from core+0x1fc to CDispInfo+0x1c0 (0x1800c9b15/23/31). On the non-restore path that code runs straight through with no branches. On the restore path the function returns at 0x1800c9948 first, so +0x1c0 keeps the value from the first load.

(3) InitializeActiveVerts-like code at 0x1800c0270 is called once per disp at 0x1800ca8f1, its only caller. It zeroes +0x198 and ORs in some bits. After all disps are loaded, the loop at 0x1800caae0 copies 16+16+8 = 40 bytes from +0x1c0 to +0x198 (0x1800caaf4, 0x1800cab02, 0x1800cab10), overwriting that. The loop at 0x1800cab30 then calls 0x1800c21b0 for every disp. The restore path joins this main path at 0x1800ca438.

(4) The only reference to 0x1800c21b0 is the rel32 at 0x1800cab46, plus its own .pdata entry. There is no abs64 pointer (so no vtable slot) and no other RVA; a tail-jump would also have shown up as a rel32. It puts rsi+0x198 at helper+0 and passes it to 0x1800bf4a0 at 0x1800c23ca. The index bound is 6*(side-1)^2, built at 0x1800c21f7-0x1800c2255 and passed to mesh vcall +0xb0. The index count emitted is stored to +0x28.

(5) 0x1800bf4a0 has no other outside caller: it calls itself at four points and is called from 0x1800c23cb. For each child centre it tests the bit with `and [activeVerts+idx/32*4], 1<<(idx&31)` and recurses only when the bit is set. The leaf emitter 0x1800bf210 takes a neighbour vertex only if `bt` at 0x1800bf434 is set (`jae` skips it). So the comparison direction is right: inactive vertices are skipped.

Refutation scan: I listed every .pdata function that writes to [reg+0x198..0x1bf] and also reads [reg+0x268]. The only real writers are InitializeActiveVerts (load-only, and overwritten) and the load's copy. The other hits (0x1800c21b0, 0x1800c75c0, 0x18029d6f0, 0x18015c170, 0x18024a010) are stack locals addressed through rbp or rsp.

Caveats: that scan is a heuristic. It would miss a memcpy, or a write through a pointer in a function that never reads +0x268. Also, F14 only covers what the tessellator builds. It does not show that every view (shadow depth, flashlight, water, 3D sky) draws displacements from this index list. 6*(side-1)^2 is the size passed to the allocation vcall, not a limit the template checks. Full notes are appended to (scratch) verify_13.md.

### F15 (confirmed)

Statement: The engine recomputes displacement vertices from the base face's 4 points and the dispverts via CCoreDispInfo::Create and GenerateDispSurf, for both render and collision. GenerateDispSurf is unoptimized scalar float32 in source order with no FMA.

Effect on the design, as the audit saw it: E3'' confirmed. Exact float32 emulation is possible. Sewn-edge bit-equality is not implied and must be checked numerically or given a tolerance.

**Correction.** The claim stands. Three wording precisions:
(a) Only GenerateDispSurf's own body is unoptimized. The helpers it calls are optimized code, but still scalar float32 with no FMA and the same per-component operation order, so the rounded results are unaffected.
(b) The elevation test is `ucomiss 0,[this+0x10]; je skip` with no parity check, so a NaN m_Elevation counts as zero, unlike C++ `!=`. The point is moot because m_Elevation is 0 in the engine, but that comes from the constructor in the on-disk source and was not checked in the binary.
(c) The "4 base points" are the face vertices rotated first, on both paths, by FindSurfPointStartIndex (0x1801607f0: nearest to ddispinfo startPosition by squared distance, strict <, initial 1e9f) and AdjustSurfPointData (0x1801599b0). An emulator must reproduce that rotation.

Not verified here:
- The collision tree's copy from the core disp (CDispCollTree::Create, a vtable slot) rests on SDK source on disk only.
- The MXCSR FTZ/DAZ state at load time, which bit-exact emulation also assumes.

**Verifier's evidence.** Reproduced independently on x64 engine.dll (sha256 adba182f...c5a6, 5,211,744 bytes). REA opened the binary but had no decompiler: ghidra, ida and kuna were not configured, and rizin failed with ERR_REA_WINDOWS_NATIVE. So I ran the GNU objdump that REA wraps directly, plus my own Python rel32, pointer, .pdata and string scanners.

GenerateDispSurf (0x180160a60-0x180161205):
- The body is /Od style. It holds no mulss (multiplies are in helpers) and no FMA, packed or ymm instructions.
- ooInt = 1.0f/(float)(postSpacing-1). The constant at 0x18035b934 is 0x3f800000 (1.0f). postSpacing = (1<<power)+1, from 0x180162210.
- edgeInt0 = p1-p0 and edgeInt1 = p2-p3, each scaled by ooInt through VectorScale 0x1801632e0.
- In the column loop: FlatVert = endPts0 + segInt*(float)j, via operator* 0x180159940 and operator+ 0x180159970. It is copied into m_Vert (copy 0x180159910). Then elevNormal is added only if m_Elevation != 0, then SubdivPos (+0x1c), then FieldVector (+0) * FieldDistance (+0xc).
- Vertex stride 0x90; offsets match CoreDispVert_t in src/public/builddisp.h:669 on disk. The sequence matches builddisp.cpp:1916-1998 on disk.
- The helpers are optimized but scalar mulss/addss, with per-component order preserved.

Callers (full .text scan):
- Create 0x1801605a0 is called only from 0x1800ca89e and 0x18016db71. No data pointers to it exist.
- GenerateDispSurf is called only from Create (0x1801605d0).
- .pdata places the two call sites in 0x1800ca0b0 and 0x18016d460. Their strings identify them as DispInfo_LoadDisplacements (render) and CMod_/CollisionBSPData_LoadDispInfo (collision).
- At 0x18016db64, `cmp [rbp+0x12c],4` reads the point count at surface+4 inside the core disp at rbp+0x110. Create follows; then the coll tree's virtual Create is called with the core disp.
- Create itself also checks the point count is 4 (0x1801605c2). Its call order matches builddisp.cpp:2003.

The render positions are not modified afterwards. 0x1800c9b60 copies core vert +0x28..0x30 bit-for-bit into the render vertex. The neighbour smoothing passes 0x1800c7af0, 0x1800c81e0 and 0x1800c8aa0 write only vertex offsets 0x40-0x60 (normals and tangents).

Notes are appended to (scratch) verify_14.md; dumps and scripts are in a192/v14/.

### F16 (confirmed)

Statement: Displacements are listed in the leaves their collision tree's AABB touches, through one list shared by render and collision.

Effect on the design, as the audit saw it: If AABB-based, the listing is a superset of the leaves occupied, which is conservative. Do not rely on a tighter listing.

**Correction.** F16 should move from "partly" to established. The audit said the builder was not in the binary; it is. 0x18016f9e8 is one interior .pdata chunk of CM_DispTreeLeafnum, which starts at 0x18016f960. CM_LoadMap (0x180169a60) calls it unconditionally on a fresh load, at 0x180169b02 with &g_BSPData (0x18073e430). The two pieces of the builder sit in the binary:
- BuildLeafListForDisplacement at 0x18016f3b0: it takes the CDispCollTree AABB (mins at tree+8, maxs at tree+0x18, skips trees whose power at +0x30 is 0) and pushes it down the tree with BOX_ON_PLANE_SIDE, inline for axial planes and through 0x180276740 for the rest;
- WriteLeafList at 0x180170150.

Render and collision do not just share the layout, they share the memory. Mod_LoadLeafs (0x180102310) sets worldbrush+0x1b0 to g_BSPData+0x138, the pointer CM_DispTreeLeafnum allocated, and copies each collision leaf's +0xc/+0xe into the render leaf's +0x4c/+0x4e.

The statement needs four caveats, all read from the binary:
- A. The walk uses a 1024-entry ring queue with no overflow check. Past 1023 pending nodes it stops early and drops leaves.
- B. List starts, counts and entries are 16-bit, so more than 65535 displacement-leaf references in a map wrap.
- C. The plane test counts exact contact as front only.
- D. A displacement whose tree has power 0 is in no leaf, so it is never drawn.

Two things are not established from the binary:
- That the box is the collision verts plus the base face points, padded by 1.0. This comes only from SDK source on disk.
- That the loader's map pointer (0x18069fda0) and the renderer's worldbrush pointer (0x180752638) name the same object. This was inferred from matching field use, not traced.

**Verifier's evidence.** REA opened engine.dll (sha256 adba182f...c5a6) but could not decompile: provider_unavailable (no Ghidra or IDA, Hopper unsupported, Kuna rejects PE). I read capstone disassembly by hand with my own scripts in (scratch) v15/.

CM_DispTreeLeafnum, 0x18016f960:
- 0x18016fad1 `lea r8,[rip+0x231e58]` points at 0x1803a1930, the bytes "CM_DispTreeLeafnum\0". It is the name passed to the hunk allocation at 0x18016fae5, whose result is stored at pBSPData+0x138 (count at +0x140).
- It calls 0x18016f3b0 for each displacement (0x18016fab1..ac4), then 0x180170150 (0x18016fafe).

BuildLeafListForDisplacement, 0x18016f3b0:
- tree = g_pDispCollTrees + idx*0x158; returns if [tree+0x30] == 0.
- mins = tree+8..0x10, maxs = tree+0x18..0x20. This matches m_mins/m_maxs/m_nPower in the SDK's dispcoll_common.h (lines 305-315).
- The start node is the headnode of map_cmodels[0].
- The ring queue indices use `and 0x800003ff`, and nothing checks for overflow.
- Leaf: appends `not node`. Axial node: `dist <= mins[t]` gives 1, `dist < maxs[t]` gives 3, otherwise 2. Other planes go to 0x180276740: 1 if dist1 >= dist, OR 2 if dist2 < dist.
- Side&1 queues node+8, side&2 queues node+0xc.

WriteLeafList, 0x180170150: fills cleaf +0xc (start) and +0xe (count); the running start total is a 16-bit add (`add r9w` at 0x180170234).

Mod_LoadLeafs, 0x180102310:
- It runs in Map_LoadModel (0x1800ffc40) after the CM_LoadMap call at 0x1800ffd01, and is logged as "  Mod_LoadLeafs".
- 0x1801024e0..50d copies cleaf+0xe to mleaf+0x4e and cleaf+0xc to mleaf+0x4c (cleaf stride 0x10, mleaf stride 0x50, read from g_BSPData+0xd0).
- 0x180102516 `mov [rdx+0x1b0], [0x18073e568]`, and 0x18073e568 = g_BSPData+0x138.

DrawDisplacementsInLeaf, 0x1800db730:
- It walks leaf+0x4e (count) and leaf+0x4c (start) through the word array at [worldbrush]+0x1b0.
- It contains no comiss and no plane load.
- Its callers are 0x1800df950, 0x1800dfc30 and 0x1800e078a.

A scan of every .text writer of a qword at [reg+0x1b0] found no other path that loads this list.

Full notes are appended in (scratch) verify_15.md.

### F17 (confirmed)

Statement: Static props are added to the client leaves listed for them in the static prop lump. Props with 0 leaves are not added.

Effect on the design, as the audit saw it: Confirms refute_restructure #3. Prop visibility follows VBSP's collision-hull leaf list, not the drawn model.

**Correction.** Two corrections to the wording; the fact itself holds.
1. The "Static prop in 0 leaves!" warning fires only when ShouldDraw() is true and LeafCount is 0. A prop with ShouldDraw() false gets a renderable handle, but no leaves and no warning.
2. ShouldDraw (0x180206220) is !(prop+0x3f & STATIC_PROP_NO_DRAW). The engine sets that bit itself when the lump's m_nMinDXLevel or m_nMaxDXLevel excludes the running DX level (0x180205395..0x1802053b1). A NO_DRAW bit stored in the file is dropped, because the lump flags are masked with 0x61 (0x18020537a).
Either case makes a prop draw less, never more, so the fact still holds for the proof.
The function cited at 0x180205abe is a .pdata chunk. The real function is CStaticPropMgr::LevelInitClient at 0x180205a40, slot 3 of the CStaticPropMgr vtable at 0x1803b5fa0.

**Verifier's evidence.** REA could not analyse the binary: read_bytes and resolve_containing_procedure returned provider_unavailable (Ghidra, IDA and Kuna not configured, Hopper not supported on win32). All evidence is my own capstone 5.0.7 and pefile disassembly. The scripts are in (scratch) v16/. Binaries: SDK 2013 MP bin/x64/engine.dll (sha256 adba182f…, the same as the audit's) and HL2DM hl2mp/bin/x64/client.dll (6,420,120 bytes). Full notes are in (scratch) verify_16.md.

1. Function and loop:
- The function at 0x180205a40 is slot 3 of a vtable whose RTTI locator (0x18041dcc0, offset 0) names .?AVCStaticPropMgr@@.
- The loop runs over m_StaticProps ([mgr+0x38], count [mgr+0x48], stride 0xc0).
- For each prop it calls [0x1805218b0] vtable slot 0 (CreateRenderableHandle) with prop+8 and bIsStaticProp=1.
- It then calls IClientRenderable +0x18 (ShouldDraw). False jumps to the next prop.
- Then it calls +0x40 (RenderHandle).
- If word [prop+0x42] is not 0, it calls leaf-system vtable +0x10 with (handle, LeafCount, [mgr+0x58] + word[prop+0x40]*2). Otherwise it calls Warning with the string at 0x1803b6368, "Static prop in 0 leaves! %s, @ %.1f, %.1f, %.1f\n".

2. The global 0x1805218b0:
- It is written only from the client factory call for "ClientLeafSystem002" (0x18006e7e0), with a fallback write for "ClientLeafSystem001" (0x18006e804).
- Its only uses are this loop, ChangeRenderableRenderGroup (0x1802029f3) and RemoveRenderable (0x180205e8e). So this loop is the only place in engine.dll that calls AddRenderableToLeaves.
- The slot order comes from the SDK headers on disk: E:/GitHub/source-sdk-2013/src/public/engine/IClientLeafSystem.h and src/public/iclientrenderable.h.

3. The client side:
- The ClientLeafSystem002 object 0x18060be20 has the vtable 0x1803f9090 (.?AVCClientLeafSystem@@).
- Slot 2 (0x1800dc670) loops over the leaves calling AddRenderableToLeaf(pLeaves[j], handle), then sets the area. This matches clientleafsystem.cpp:1190 in the SDK on disk.
- Slot 0 (0x1800de310) gives a static prop flags 2 or 3 and no HASCHANGED flag, and never adds it to the dirty list. So a static prop is never re-inserted into leaves from its bounds.

4. Where the leaf numbers come from:
- The prop init function at 0x18020525a copies lump+0x1a to prop+0x40 and lump+0x1c to prop+0x42. In StaticPropLump_t (src/public/gamebspfile.h on disk) those offsets are m_FirstLeaf and m_LeafCount.
- [mgr+0x58] is filled by 0x180206360: it reads a count, resizes a vector of u16, then copies count*2 bytes in with buf.Get.

5. Load path:
- LevelInitClient's only call site is 0x18008bdf1. It goes through the StaticPropMgr() accessor 0x180206260, and is the only one of that accessor's 39 callers that calls slot 3.
- The function there references the strings "CL_FullyConnected", "FinishedMapLoad" and "*** Map Load Complete".
- That function is called from 0x1800a40c0, inside the signon-state handling (strings "LevelInitPreEntity: end %d" and "CClientState::SetSignonState: end %i"), so it runs at every map load.
- The only bypass is the byte flag at 0x1806da970. It skips the whole loop, so no static props get leaves at all.

Not checked: the audit's extra sentence that the client draws renderables from the leaves in the world list. It is not part of F17's claim.

### F18 (confirmed)

Statement: Detail props are binned by the lump's m_Leaf and drawn when that leaf is in the world list and within cl_detaildist (1200).

Effect on the design, as the audit saw it: Confirms R4. Detail props are drawn by their origin leaf only; they are not occluders.

**Correction.** Confirmed, with three refinements and one tooling note.

1. "Within cl_detaildist" is two separate tests:
   - The leaf must touch a sphere of radius cl_detaildist around CurrentViewOrigin. This is the engine's EnumerateLeavesInSphere, and its leaf test was not checked.
   - Each object gets alpha 0 when its squared distance is at least cl_detaildist^2 / FOVfactor. Zoom raises that per-object distance, but the sphere radius stays unscaled.
2. cl_detaildist defaults to "1200", but it is registered with flags 0, so it is a plain client cvar the user can change. The proof must not rely on 1200.
3. "Drawn" here means submitted to the render list. I did not check whether an opaque model with alpha 0 is dropped later (CDetailModel IsTransparent/DrawModel). That only affects the distance half.

Which PVS row builds the world list (main view, 3D skybox, water views) is a separate fact. The frame stamp comes from the main view's sphere, so it can only remove leaves from other views.

Tooling: REA's analysis providers were unavailable on this host (Ghidra and IDA not configured, Kuna refuses PE files). All evidence comes from pefile+capstone scripts under a192/tools and a192/v17.

Notes are in (scratch) verify_17.md.

**Verifier's evidence.** Binary: HL2DM hl2mp/bin/x64/client.dll, sha256 1c1955818a24f312dc1e5b5370e633e916235a0277cf73fc84daebfe35ee7d0f. The SDK install only has a 32-bit sourcetest client.dll, which was not used.

1. m_Leaf read and binning (the audit had not disassembled this):
   - Chunk 0x1800febf3 reads 0x34-byte records into [rbp-0x70]. 0x34 is sizeof(DetailObjectLump_t) in the on-disk src/public/gamebspfile.h, where m_Leaf is at offset 0x1a.
   - 0x1800fec5d does `movzx ecx, word [rbp-0x56]`, i.e. reads m_Leaf, and compares it with curLeaf.
   - When the leaf changes, it calls ClientLeafSystem slot +0x40 (SetDetailObjectsInLeaf, 0x1800e0470) at 0x1800fecf8, and again for the last leaf at 0x1800ff184. That function stores first/count at ClientLeaf_t+6/+8.
   - These are the only call sites of +0x40 through g_ClientLeafSystem (0x180552998, vtable 0x1803f9090). Fast sprites go through slot +0x30 with the same leaf.
   - Our VBSP sets m_Leaf = ComputeDetailLeaf(origin) and sorts the lump by leaf (detailobjects.cpp:502, 534, 885).

2. Distance stamp:
   - BuildDetailObjectRenderLists (0x1800f8e70) sets [this+0xf8] = cl_detaildist^2 / FOV factor. The cvar object is 0x18060d7f0, its parent pointer is at +0x38, and the value is at +0x54.
   - It then calls ISpatialQuery slot +0x18 (EnumerateLeavesInSphere) with CurrentViewOrigin, radius cl_detaildist, enumerator this+8, and the frame number from BuildWorldListsNumber.
   - EnumerateLeaf (0x1800f9cb0, in the second vtable at 0x1803fcbe0) calls DrawDetailObjectsInLeaf (slot +0x50, 0x1800de690) at 0x1800f9da1. That function only stamps ClientLeaf_t+0xc = frame; it does not test the world list. This is the only caller of +0x50.
   - Per object: `comiss sqDist,[this+0xf8]; jae` gives alpha 0.
   - The cvar is registered at 0x18000d390 as "cl_detaildist", default "1200", flags 0.

3. World-list gate:
   - Slot +0x58 (0x1800e05f0) is ShouldDrawDetailObjectsInLeaf: true when stamp == frame and (count != 0 or the sprite data is set).
   - Opaque path: CollateRenderablesInLeaf (0x1800dd640) is called only from BuildRenderablesList (0x1800dd260, call at 0x1800dd38b), which loops over worldListInfo->m_pLeafList. Its detail block at 0x1800dda96 requires the info flag bit 0 and this->+0x58, then calls GetDetailModel (+0x70).
   - Translucent path: DrawTranslucentWorldAndDetailPropsInLeaves (0x1801c3b00) and DrawTranslucentRenderables (0x1801c3342) build the detail leaf list only from world-list leaves that pass +0x58, then call RenderTranslucentDetailObjects (+0x90, 0x1800fc630). Neither it nor the InLeaf variant (0x1800fd110) has any direct E8/E9 call in .text.
   - The DetailObjectSystem() accessor has only five callers, all accounted for.

Not checked: the engine-side sphere test, any other writer of the +0xc stamp, and how CDetailModel handles alpha 0.

### F19 (not confirmed)

Statement: The main view's zNear is VIEW_NEARZ = 7.0. The skybox's zNear is 2.0.

Effect on the design, as the audit saw it: E4's near 7 confirmed. The skybox needs its own bound. Recompute refute_restructure #4's R_near figures from 7 and the real FOV range.

**Correction.** Main view zNear is 7.0 (GetZNear) only when the player is on foot. SetUpViews stores 7.0, then passes &zNear by reference into the player's CalcView. In a vehicle, C_BasePlayer::CalcView calls IClientVehicle::GetVehicleClipPlanes, which sets zNear = 6.0 for C_PropJeep, C_PropAirboat, C_PropCannon, C_PropCrane and C_PropVehicleDriveable. HL2DM's server.dll ships prop_vehicle_jeep, airboat and crane. VR mode (code present in client.dll) sets zNear = 0.1 times vr_projection_znear_multiplier; this comes from source only. The skybox zNear of 2.0 (in sky units) is confirmed. E4's near bound of 7 is not a lower bound.

**Verifier's evidence.** Checked in HL2DM x64 client.dll (sha256 1c195581...0f, the audit's file). REA could not read it here (Ghidra, IDA and Kuna not configured; rizin fails with ERR_REA_WINDOWS_NATIVE), so I used pefile 2024.8.26 and capstone 5.0.7.

The parts that hold:
- **CViewRender vtable.** The RTTI COL 0x1804ef240 at 0x18042e8e8-8 names .?AVCViewRender@@.
- **Entry 27 returns 7.0.** Entry 27 is 0x1801aac40 = `movss xmm0,[rip+0x257e48]; ret`. The operand resolves to 0x180402a90, which holds bytes 0000e040 = 7.0f.
- **Entry 27 is GetZNear.** Entry 28 (0x1801aac50) matches GetZFar: r_farz < 1, mapextents*1.732, fog farz. That fixes index 27 as GetZNear, matching iviewrender.h in E:/GitHub/source-sdk-2013. view.h is not under source-extreme-mapping-tools/src.
- **SetUpViews stores it.** SetUpViews is at 0x1801ac490 and OnRenderStart (vtable[4]) calls it first. It calls vcall +0xd8 at 0x1801ac4ed and stores the result at [this+0x68] = m_View.zNear; CViewSetup's zNear is at 0x58 and m_View is at this+0x10.
- **Skybox 2.0.** At 0x1801c141b the skybox runs `mov [rdi+0x68],0x40000000` (2.0f). The next store, `[rdi+0x6c],0x475db3d7`, is MAX_TRACE_LENGTH. ViewSetupVis is at 0x1801c14c1.

The part that fails:
- **zNear goes to the player by reference.** At 0x1801ac590-0x1801ac5ac, SetUpViews calls pPlayer->CalcView through vtable +0x738 with r9 = &this+0x68.
- **The HL2MP player forwards it.** C_HL2MP_Player's vtable (0x180464bd0) has 0x18020cae0 at +0x738. When alive, it calls C_BasePlayer::CalcView (0x18004e580) at 0x18020ce2f with r9 unchanged.
- **The base player hands it to the vehicle.** 0x18004e580 resolves the vehicle handle at +0x16cc and calls GetClientVehicle (+0x2a0). At 0x18004e675 it calls vehicle vfunc +0x68 with rdx = &zNear. That is index 13, GetVehicleClipPlanes in iclientvehicle.h order.
- **The vehicle writes 6.0.** In the RTTI sub-vtables of C_PropJeep, C_PropAirboat, C_PropCannon, C_PropCrane and C_PropVehicleDriveable, index 13 is 0x1801f5770 = `mov dword ptr [rdx],0x40c00000 (6.0f); ret`. This matches c_prop_vehicle.cpp:218.

Other checks:
- The client and engine strings have no near-plane ConVar.
- vr_projection_znear_multiplier is present in client.dll; the VR zNear code is a source lead only.

Notes: (scratch) verify_18.md

### F20 (not confirmed)

Statement: The server clamps fov_desired to [75, 90]. The client widens the FOV by aspect ratio. point_camera FOV is mapper-set.

Effect on the design, as the audit saw it: A near-plane bound must use the worst aspect (about 106 degrees horizontal at 16:9) or take the FOV as a parameter.

**Correction.** In HL2DM the server never clamps or even reads fov_desired. The [75,90] clamp at 0x1801f9bd9 is real, but it sits in CGameRules::ClientSettingsChanged (0x1801f9a40), and only the CGameRules, CSingleplayRules and CHalfLife2 vtables reach it (slot 79). HL2DM installs CHL2MPRules. Its ClientSettingsChanged (0x1804950a0) calls CTeamplayRules (0x1802ea200), which reads name and hap_HasDevice only and calls no base class; CMultiplayRules (0x1801f9990) reads hap_HasDevice only. The default FOV is CGameRules::DefaultFOV 90, and the client's GetDefaultFOV caps it at MAX_FOV 90 (source only). Zoom, vehicle and demo FOVs replace the default. The aspect scaling is established in the binary, not just in source. CViewRender::Render (client 0x1801ab560) computes fov' = 2*atan(tan(fov/2)*r)*180/pi with r = ScreenAspect*0.75. r is capped at 1.3875 (1.85:1) when sv_restrict_aspect_ratio_fov applies (>0 with windowed mode and maxClients>1, or ==2); the cap only narrows. point_camera was not checked in the binary.

**Verifier's evidence.** REA could not analyse the binary: resolve_containing_procedure returned provider_unavailable (no Ghidra or IDA; Kuna does not take PE). Evidence is my own capstone and pefile disassembly of the HL2DM x64 server.dll (sha256 77d0a885...93c8b) and client.dll. Scripts are in (scratch) v19/.

Server, the clamp itself: the chained fragment 0x1801f9bad belongs to parent 0x1801f9a40. Its sequence is lea "fov_desired" (0x180650f20), engine vt+0x1b8, atoi 0x180585664, cmp eax,0x4b/jge/mov 0x4b; mov ecx,0x5a/cmovg, then SetDefaultFOV 0x180278760. This matches gamerules.cpp:869-874.

Server, who reaches it:
- No direct E8/E9 call targets 0x1801f9a40.
- Its address appears only at slot 79 of the vtables of CGameRules (0x180650958), CSingleplayRules (0x1806afd98) and CHalfLife2 (0x1806facc0), identified by RTTI.
- Slot 79 of CMultiplayRules (0x1806786b8) is 0x1801f9990, which uses only hap_HasDevice.
- Slot 79 of CTeamplayRules (0x1806c00b8) is 0x1802ea200, which uses name and hap_HasDevice.
- Slot 79 of CHL2MPRules (0x180791a68) is 0x1804950a0, which ends with call 0x1802ea200 at 0x18049531c.
- InstallGameRules at 0x180494880 does lea "CHL2MPRules" and jmp to the CreateGameRulesObject function at 0x1801fb4a0.
- "fov_desired" has one RIP reference in server.dll, and the HL2DM client.dll does not contain the string.
- SDK source on disk (E:/GitHub/source-sdk-2013 at 11a677c3) agrees: multiplay_gamerules.cpp:1868 and teamplay_gamerules.cpp:236 have no BaseClass call.

Client, the scaling: ScaleFOVByWidthRatio is at 0x1801ac440 (constants pi/360 and 57.2958 as doubles). In CViewRender::Render, the VPROF string is referenced at 0x1801ab5a8 and "sv_restrict_aspect_ratio_fov" at 0x1801ab814. The constants are 0.75 at 0x1803c67b0, 1.3875 at 0x18042efa8 (minss), pi/360 at 0x1803d0db0 and 180/pi at 0x1803cefc8. The fov written to +0x38 is at 0x1801ab888-0x1801ab8ca. This matches view.cpp:1071-1084. Full notes are in (scratch) verify_19.md.

### F21 (confirmed)

Statement: Server transmit always sends entities in the player's sky area (by area match) and sends the rest by IsInPVS from the eye origin plus camera origins. It does not add the sky_camera's PVS.

Effect on the design, as the audit saw it: A wrong skybox drop hides only client world faces and props, not networked entities. Other wrong drops also stop entities from being transmitted.

**Correction.** The verdict stands; three precision points.

(a) "Always sends sky-area entities" applies only to entities that reach the PVS-check stage: FL_EDICT_PVSCHECK, or FULLCHECK whose ShouldTransmit returns PVSCHECK. DONTSEND entities are never sent, and ALWAYS entities are sent regardless of area.

(b) IsInPVS is gated by area connectivity before the cluster bit test. Besides the area test and IsInPVS there are three more send paths, and none of them adds a PVS row:
- sv_force_transmit_ents (cheat and dev-only);
- HLTV/Replay recipients, which get no PVS cull at all;
- the parent walk at 0x1801eaa4a: a child that fails IsInPVS is still sent if a network ancestor is already marked, is ALWAYS (directly or through FULLCHECK), or itself passes IsInPVS.

(c) "Camera origins" means two things. One is point_camera origins: active cameras whose target passes IsInPVS and the area check, added by the HL2/HL2MP player's SetupVisibility override. The other is the intro-script origin. When a view entity is set, its eye replaces the player's eye.

**Verifier's evidence.** Checked in HL2DM x64 server.dll (E:/Steam/steamapps/common/Half-Life 2 Deathmatch/hl2mp/bin/x64/server.dll, 10,696,344 bytes, sha256 77d0a885...393c8b). The SDK Base 2013 MP install only has a 32-bit sourcetest server.dll. REA had no decompiler provider here (provider_unavailable), so all reading used capstone + pefile with my own scripts in scratchpad/a192/v20. Layouts and vtable slots come from the on-disk headers src/public/eiface.h, edict.h and iservernetworkable.h.

(1) The function is on the transmit path. 0x1801ea895 is a chained-unwind fragment of the function at 0x1801ea820. That function's only pointer sits at 0x18064ece0, which is slot 6 (CheckTransmit) of the vtable at 0x18064ecb0. That vtable's RTTI names .?AVCServerGameEnts@@. In engine.dll (SDK x64), SV_ComputeClientPacks at 0x18013fdb3 handles each client in turn. It first calls SetupPackInfo 0x180131840, which calls ClientSetupVisibility (slot 8, +0x40) with pvs = packinfo+8 = m_PVS at 0x18013189a. It then calls CheckTransmit (+0x30) on the same packinfo at 0x18013ff77. Nothing in between writes m_PVS.

(2) The sky test. 0x1801ea8bc loads r13d = [player+0xae8]. 0xae8 is m_Local.m_skybox3d.area: the SendPropDataTable "m_Local" has offset 0xa28 (0x1802695a1), and the SendPropInt "m_skybox3d.area" has offset 0xc0, 8 bits (0x1802822a1). At 0x1801eaa10, cmp eax(AreaNum, IServerNetworkable slot 5 = +0x28),r13d / jne. When they are equal it calls SetTransmit(pInfo,true) and moves to the next entity, so the comparison direction was read correctly. Otherwise it calls IsInPVS 0x1802c5c70, then tests sv_force_transmit_ents. At 0x1801eab42 (the HLTV/Replay branch) equal gives SetTransmit(true) and unequal gives SetTransmit(false), so both send.

(3) IsInPVS 0x1802c5c70 first checks area connectivity: pInfo->m_Areas +0x2024, count +0x2020, engine CheckAreasConnected at +0x1f8. It then tests cluster bits in pInfo+8 (m_PVS), or calls CheckHeadnodeVisible (+0x1f0) when the cluster count is negative.

(4) The ConVar at 0x1809b9160 is constructed at 0x180017d30 with name string 0x18064e478 "sv_force_transmit_ents" and flags 0x4002 (cheat + dev-only). 0x1809b9198 is cvar+0x38 = m_pParent, and m_nValue is at +0x58.

(5) No sky_camera row. ClientSetupVisibility 0x1801eaec0 (CServerGameClients slot 8) adds origins only from these sources. It calls ResetPVS (+0x1d0). It adds the view entity's EyePosition (AddOriginToPVS +0x1d8 at 0x1801eaf80). It calls player->SetupVisibility (slot 329). The CHL2MP_Player override 0x18037b960 calls CBasePlayer::SetupVisibility 0x1802795c0, which adds the eye at 0x180279606 when there is no view entity. It then calls PointCameraSetupVisibility-shaped 0x18020e9f0, which adds active point_camera origins at 0x18020eb8a, gated by IsInPVS and areas. Last comes the intro-script origin at 0x18037ba6e. UTIL_SetClientVisibilityPVS 0x18030e520 only reads the PVS. "sky_camera" occurs once in server.dll and 0 times in either x64 engine.dll.

Not followed: g_pToolFrameworkServer->PreSetupVisibility, which forwards to an engine-tools interface (tools mode only).

Notes appended to scratchpad/a192/verify_20.md.

### F22 (confirmed)

Statement: Multicast (sounds, temp entities) uses the PVS or PAS row of the origin's cluster.

Effect on the design, as the audit saw it: Wrong drops also cut sound and temp-entity reach (PAS is derived from PVS).

**Correction.** Confirmed, but the statement needs these scope limits:

1. **Single player reads no row.** With maxClients == 1 the PVS/PAS filters call AddAllPlayers (server.dll 0x1802a5de0 / 0x1802a5e40). A wrong drop cannot cut sounds or temp entities in single player.
2. **Some clients always receive.** HLTV and replay clients get the bit unconditionally (engine 0x18013c808 / 0x18013c81a). So does any client whose ear cluster is < 0 (`js` at 0x18013c848).
3. **Edge rows:**
   - An origin in cluster -1 gets an all-zero row.
   - A cluster > numclusters (the check is `jg`, so == numclusters is not caught), or missing vis data, gets an all-0xFF row.
4. **Two links were not traced in the binary:**
   - That temp entities and sounds go through CPVSFilter / CPASFilter / CPASAttenuationFilter. This rests on the on-disk SDK game source plus the 156 server.dll call sites, not on a trace of each message type. Game code can also use broadcast or single-user filters, which read no row, and the attenuation filter only removes more.
   - That the map loader fills the vis pointer at 0x18073e580 from the VISIBILITY lump. This is inferred from the dvis_t layout match only.

**Verifier's evidence.** REA could not decompile: procedure_assembly returned provider_unavailable because Ghidra, IDA and Kuna are not configured. I disassembled the binaries myself with capstone and pefile; the scripts are in (scratch) v21/.

engine.dll used: SDK 2013 MP bin/x64, sha256 adba182f...

**SV_DetermineMulticastRecipients at 0x18013c730**
- 0x18013c749: `movzx ebx, cl` takes the usepas bool.
- It then calls CM_PointLeafnum (0x180169d80) on the origin and CM_LeafCluster (0x1801699a0) on the result.
- 0x18013c75e: `mov r9d, ebx`, with r8d = cluster and edx = 0x2000, then calls CM_Vis at 0x18016b170. The claimed evidence is reproduced.
- The client loop then tests bit `[row + cl>>3] & 1<<(cl&7)`, where cl is each listener's ear-position cluster; a zero bit skips the client.

**CM_Vis at 0x18016b170**
- type must be 0..2.
- It reads dword `[vis + 4 + (cluster*2 + type)*4]`, which is dvis_t.bitofs[cluster][type] (the on-disk src/public/bspfile.h has DVIS_PVS 0, DVIS_PAS 1), then RLE-decompresses the row.
- So the row is the origin cluster's PVS or PAS row as vvis wrote it (vvis.cpp:672 writes bitofs[i][DVIS_PAS]).

**Is it on the path**
- The only code ref is a jmp in the thunk at 0x18014abd0.
- That thunk is slot 41 of the vtables `.?AVCVEngineServer@@` (0x18039a6f0) and `.?AVCVEngineServer22@@` (0x18039b460).
- In the on-disk eiface.h, slot 41 of IVEngineServer is Message_DetermineMulticastRecipients.
- HL2DM x64 server.dll stores the VEngineServer023 interface in global 0x1809b8eb0 (at 0x1801eb909).
- AddRecipientsByPAS (0x1802a5dd0, `mov dl,1`, 130 direct call sites) and AddRecipientsByPVS (0x1802a5e30, `xor edx,edx`, 26 sites) call `[rax+0x148]` on that global. This matches recipientfilter.cpp in the on-disk source-sdk-2013 at commit 11a677c3.

Notes are in (scratch) verify_21.md.

### F23 (confirmed)

Statement: In the static draw path, a face with HAS_PRIMS (bit 15) is drawn from its first primitive's index list (+startVert) as a triangle list, regardless of type or vertCount. Faces without primitives are drawn as fans.

Effect on the design, as the audit saw it: Accept a primitive face only when it has exactly one TRILIST primitive with vertCount 0, else refuse it or emulate 'first primitive as list'.

**Correction.** The static-path statement holds, with three corrections. (1) Bit 11 is explained now. Mod_LoadFaces (0x180101850) sets flag 0x800 exactly when dface_t.dispinfo != -1, so it marks a displacement face. On that same branch the loader skips the primitive setup, so bit 15 (HAS_PRIMS) is never set together with bit 11. That makes Static's "use primitive 0" branch unreachable for loaded faces. The flashlight pass (CShadowMgr::RenderFlashlights, 0x1801289b0) skips bit-11 faces outright. (2) "Regardless of vertCount" is true of the index-building code only. Mod_LoadFaces also sets SURFDRAW_DYNAMIC (0x80) when the first primitive's vertCount > 0, and Static sends any sort group whose first surface has 0x80 to the dynamic routine 0x1800e3d40. A face with vertCount > 0 therefore takes the list path only if it shares a sort group whose first surface is not dynamic. Whether sort assignment rules that out was not established. (3) Static runs only when mat_forcedynamic == 0 (default "0", FCVAR_CHEAT) and MaterialSystem_Config_t.bDrawFlat == 0. The bDrawFlat offset comes from the header in the repo. Not followed: the dynamic routine 0x1800e3d40; the Z-fill/shadow-depth helper 0x1800e7740 checks the first primitive's vertCount at +0xa and branches to 0x1800e7e13, which was not read.

**Verifier's evidence.** REA's decompiler was unavailable (provider_unavailable: no Ghidra, IDA or Kuna configured), so I read capstone disassembly of the x64 engine.dll (5,211,744 bytes) with function bounds from .pdata. Scripts and dumps are in (scratch) v22/. Notes are appended to (scratch) verify_22.md.

Function and caller: 0x1800e2ab0..0x1800e3a08 loads the tag "Shader_DrawChainsStatic" (0x18038d800) at 0x1800e2b05 and "BuildIndicesForWorldSurface" (0x18038d898) at 0x1800e301a. Its only caller is 0x1800e2860, inside "Shader_DrawChains" (0x1800e2750). That caller picks Static when mat_forcedynamic's m_nValue == 0 (ConVar at 0x18069a240, registered at 0x1800064f0) and config+0x3f == 0; otherwise it calls 0x1800e3d40 for every sort group.

Static's per-surface loop:
- 0x1800e307f tests bit 15 of [surf]; if clear, 0x1800e3165 calls the fan 0x1800da8b0.
- If set, 0x1800e308a tests bit 11: set gives primitive id 0 (edx is always 0 here); clear gives word [surfaces1 + ((surf - [w+0xe8]) >> 6)*16 + 0xe].
- Primitive record = [w+0x148] + id*12. The loop runs i < word [rec+6], and each index is word [[w+0x168] + (word[rec+4] + i)*2] + word [surf+0x18] + the builder's offset (0x1800e3100..0x1800e315a).
- [rec+0] (type), [rec+8], [rec+0xa] and numPrims are never read.

Triangle list: the mesh primitive type is set to 2 (0x1800e2cf5..0x1800e2d18), and 2 is MATERIAL_TRIANGLES in imaterialsystem.h on disk. The index-count switch at 0x1800e3200 matches that enum.

Fan 0x1800da8b0 (body to 0x1800dab26): emits (b, b+i+1, b+i+2) for i < vertCount-2, with vertCount = byte [surf+3] and b = word [surf+0x18] + offset.

Loader: Mod_LoadFaces (0x180101850, its function references the string "Mod_LoadFaces: funny lump size"). The face offsets match dface_t in src/public/bspfile.h. dispinfo != -1 sets 0x800 and jumps past the primitive code (0x180101d74). Otherwise numPrims & 0x7fff != 0 sets bit 15 (0x180101da0), and the first primitive's vertCount > 0 also sets 0x80 (0x180101dc2).

Other writers of these bits: a whole-binary scan found only one memory write of 0x800 to surface flags, the one in Mod_LoadFaces. I opened 3 of the 10 register `bts ...,0xf` hits (0x1800fbba2, 0x1800eb256, 0x1800ed2f1); none writes surface flags. The other 7 were not opened.

Flashlight: 0x180128eac skips bit-11 faces; the rest of that pass uses the same first-primitive list and the same fan.

### F24 (not confirmed)

Statement: Other engine PVS consumers: GetPVSForOrigin and CheckOriginInPVS (server interface), voice and a debug leaf print. The server's UTIL_FindClientInPVS, GetPVSForCluster and CheckBoxInPVS feed AI and sounds.

Effect on the design, as the audit saw it: Drop soundness is a gameplay property as well (NPC client finding, voice, sound), not only rendering.

**Correction.** Two of the four engine functions are misidentified, and several consumers are missing.

1. 0x180149ca0 is IVEngineServer::GetPVSForCluster (vtable slot 12). Its Sys_Error text says "GetPVSForOrigin", but it takes a cluster argument, not an origin, and there is no engine GetPVSForOrigin.
2. CheckOriginInPVS is at 0x180149d10 (slot 13), not 0x180149ca0.
3. 0x18013bf50 is not voice code. It is the body of IVEngineServer::AddOriginToPVS (slot 59 thunk -> 0x18013be10 -> 0x18013bf50). It ORs the origin cluster's PVS row into the buffer that ResetPVS (0x18013d2d0, slot 58) set up. This is the transmit PVS: the server's ClientSetupVisibility (server 0x1801eaec0) and SourceTV (engine 0x18019aef0) both build it. The real voice function, 0x18013c130/0x18013c160, calls no CM_* function.
4. GetPVSForCluster and CheckBoxInPVS are engine functions (slots 12 and 14) that the server calls, not server functions. UTIL_FindClientInPVS is matched in the binary at server 0x18030c290 (calls CheckBoxInPVS) and 0x18030c310 (calls CheckOriginInPVS). Its row comes from 0x18030c5f1 (GetClusterForOrigin, then GetPVSForCluster).
5. The audit leaves out these consumers:
   - CheckHeadnodeVisible (slot 62, 0x18014a860 -> 0x180169810). The server calls it at 0x1802c5b90 through slot 0x1f0; it decides entity transmission.
   - IVEngineClient IsBoxInViewCluster (0x1800706a0).
   - IVEngineClient slot 0, GetIntersectingSurfaces (0x18006fdc0).
   - Multicast (0x18013c730).
6. The debug print is confirmed and is debug-only: it is gated by mat_leafvis (FCVAR_CHEAT).

CheckBoxInPVS goes through CM_BoxVisible, which tests at most 256 leaves.

**Verifier's evidence.** REA could not decompile here (provider_unavailable: Ghidra/IDA/Kuna not configured, Hopper unsupported on win32). Everything below is from capstone disassembly using the a192/tools scripts.

- **0x180149ca0:** len = (CM_NumClusters()+7)>>3, then CM_Vis(out, outlen, cluster = edx argument, 0), returns len. Pointers to it sit at 0x18039a750 and 0x18039b4c0, slot 12 of the vtables with RTTI .?AVCVEngineServer@@ and .?AVCVEngineServer22@@. In the on-disk E:/GitHub/source-sdk-2013 eiface.h, slot 12 is GetPVSForCluster.
- **0x180149d10:** the only function referencing the 'CheckOriginInPVS:' string. It runs PointLeafnum, then LeafCluster, then a bit test; it sits in slot 13.
- **Neighbouring slots:** slot 14 (0x180149d80) calls 0x180169240 ('CM_BoxVisible' string; leaf list max 0x100). Slots 58 and 59 are the thunks 0x18014b2a0 (jmp 0x18013d2d0, string 'SV_ResetPVS: Size %i too big') and 0x18014b290 (jmp 0x18013be10, which calls 0x18013bf50). 0x18013bf50 runs CM_Vis, then ORs the row into [0x18072fcf0], a buffer written only by SV_ResetPVS. Slot 62 (0x18014a860) calls 0x180169810.
- **Server, through [0x1809b8eb0]** (stored at 0x1801eb909 from the factory call with "VEngineServer023"):
  - 0x1801eaec0 calls vtable offsets 0x1d0 then 0x1d8;
  - 0x18030c290 calls 0x70;
  - 0x18030c310 calls 0x68;
  - 0x18030c5f1 calls 0x58 then 0x60, into g_CheckClient's buffer at 0x180a11b28 (size 0x2000);
  - 0x1802c5b90 calls 0x1f0.
- **Voice string:** referenced only by 0x18013c160, which appears in no CM_* caller list.
- **mat_leafvis:** the ConVar at 0x180595970 is registered at 0x180005bd0 with flags 0x4000. Its m_pParent at 0x1805959a8 gates 0x1800b67d0/0x1800b6814.
- **Direct CM_Vis callers**, every one accounted for: 0x18006fdc0, 0x1800706a0, 0x1800b6814, 0x18013bf50, 0x18013c730, 0x180149ca0, 0x1801c8d59.
- **CEngineClient vtable 0x180366070:** slot 0 is 0x18006fdc0 and slot 32 is 0x1800706a0 (Map_VisCurrentCluster, then CM_Vis, then CM_BoxVisible).

Full notes: (scratch) verify_23.md

### F25 (confirmed)

Statement: Area and frustum culling only remove leaves from the row. Closed areaportals (H8) can cull a witness while the target stays drawn.

Effect on the design, as the audit saw it: H8 stays an assumed mapping convention.

**Correction.** Sharpened statement: in the normal and shadow-depth walkers, after the PVS visframe test, a leaf or node with area above 0 is culled when its bit in g_RenderAreaBits is clear. Otherwise it is tested against its area's frustum in place of the main frustum.

Area culling is off, with every area drawn, in these cases:
- the viewer's leaf is CONTENTS_SOLID;
- the area state has not arrived yet (0x18053e4e2 == 0);
- r_portalsopenall is set;
- byte 0x18053e498 or 0x18053e499 is nonzero (not identified).

Two more cases switch it off: r_frustumcullworld 0 (clip flags 0x80000000 skip the cull entirely), and leaves with area 0. r_portalscloseall marks only the viewer's area.

The flood crosses a portal only when its SetAreaState open bit is set, the far area's server bit is set, the eye is no more than 0.1 behind the portal plane, and the portal's screen rect overlaps the current rect. So a closed areaportal culls every leaf of an area reachable only through it, while the viewer's own area is always drawn. That is the engine half of H8. Whether a segment can pass through another area is a question of map geometry.

Not verified:
- that the area frustum lies inside the main frustum (0x180114470 builds it from the clipped rect, but I only skimmed it);
- which server code closes a portal: door state, or func_areaportalwindow closing by fade distance per player. If windows close by distance, H8's door convention has to cover them too;
- that client.dll passes the local player's bits to SetAreaState.

**Verifier's evidence.** The claim holds, and the part the audit marked "not examined" is now checked. REA's decompiler was unavailable (provider_unavailable: Ghidra and IDA not configured, Hopper unsupported on win32), so I read capstone disassembly instead. Binary: the x64 engine.dll from SDK 2013 MP, sha256 adba182f…c5a6. Full notes are in (scratch) verify_24.md; the listings are in the a192/v24/ folder.

(1) Who calls R_SetupAreaBits 0x180113f00. There are two callers:
- 0x1800df0ae in R_BuildWorldLists. It runs only when byte 0x18069a9d8 is 0, and comes right before the shadow-depth walker 0x1800e0770 or the normal walker 0x1800e0580.
- 0x1800e01b8 in the fog-volume query 0x1800e0000 (string "R_GetVisibleFogVolume"). That is not a draw path.

R_SetupAreaBits calls R_FlowThroughArea 0x180113b60 from the viewer leaf's area (word at leaf+0x10).

(2) The flood never crosses a closed portal. At 0x180113d54 it skips a portal whose key bit is clear in 0x18053e4ca. It also skips a portal when:
- the eye is more than 0.1 behind the portal plane (comiss against -0.1f read from 0x18037892c);
- the far area's bit is clear in 0x18053e4aa;
- the portal's screen rect does not overlap the current rect.

The viewer's own area bit is always set (0x180113c71). 0x18053e4ca is the portal-open bits: its only writer, 0x18012e960, copies 32 bytes to 0x18053e4aa and 24 bytes to 0x18053e4ca, then sets the valid flag 0x18053e4e2. That matches IVRenderView::SetAreaState and the sizes 32 and 24 in the on-disk headers src/public/ivrenderview.h:281 and src/public/const.h:431-432.

(3) The leaf/node cull is 0x1801138d0. The normal, shadow-depth and fog walkers call it (call sites 0x1800e060d, 0x1800e07fb, 0x1800e0f2d). When the viewer is not in solid and the area is above 0:
- area bit clear in g_RenderAreaBits 0x1806a15d0: it returns 1, which skips the subtree;
- area bit set: it tests against that area's own frustum instead of the main one.

In 0x1800e0580 this runs only after the PVS visframe test against 0x180775394. A nonzero return only skips; nothing adds a leaf. I found no path around this. The only other code that reads the area bits is the r_DrawPortals portal-outline debug drawer at 0x1800d7a30. The topview walker calls neither the cull nor R_SetupAreaBits.
