# VRAD-RTX Active Bugs

This document tracks identified bugs inside the engine that currently require script-side mitigations or future code-level resolutions.

---

## 1. The "Lock Trap" Deadlock (Bounce #13 Hang) — **FIXED (engine-side, 2026-07-09)**

### Symptoms
When running `vrad_rtx.exe -cuda` in specific automated or piped environments (like Windows PowerShell 5.1 tests), the process will completely hang during the Multithreaded Radiosity phase (e.g., at `Bounce #13`).
- **Log Signature**: Print progress stops exactly halfway through a `0...1...2...x` block inside `RunThreadsOn(uiPatchCount, true, GatherLight)`.

### Root Cause
An architectural deadlock involving the Windows IO Pipe Buffer and the Source engine thread dispatcher.
1. The global thread dispatcher `GetThreadWork()` holds a critical section: `ThreadLock()`.
2. Inside that lock, it calls `UpdatePacifier()` to print progress dots.
3. `UpdatePacifier` performs blocking synchronous I/O (`Msg()`).
4. By Bounce #12 or #13, the process has dumped enough logging (especially during GPU Visibility phases) to **saturate the 4KB/64KB OS Pipe Buffer**.
5. Once the OS buffer is full, the next thread to call `Msg()` blocks indefinitely, waiting for the receiving script to drain the pipe.
6. Because the thread is blocked while holding the `crit` section, all other threads stall attempting to grab `GetThreadWork()`. The main thread stalls on `WaitForMultipleObjects(INFINITE)`, creating a permanent deadlock.

### Resolution (Engine-Side — APPLIED)
`UpdatePacifier` has been decoupled from the thread dispatcher lock in `src/utils/common/threads.cpp` (`GetThreadWork()`):
1. The work counters (`dispatch`/`workcount`) are snapshotted inside `ThreadLock()`, then the lock is released **before** any I/O occurs. A thread blocked writing to a full pipe can no longer stall work dispatch.
2. The pacifier draw itself is guarded by a separate dedicated critical section acquired with `TryEnterCriticalSection`: if another worker is currently drawing (or blocked on a full pipe), the update is simply skipped instead of queuing behind it. Because the pacifier only moves forward, the next successful update (or `EndPacifier`) redraws any skipped dots, so console output is unchanged in practice.

This fix lives in `src/utils/common`, so it applies to vbsp, vvis, and vrad alike.

### Residual Limitation
If the consuming process **never** drains stdout at all, any `Msg()` call anywhere in the tools can still block that one thread forever — no engine-side change can print into a pipe nobody reads. The fix guarantees the dispatcher and the other workers keep running. Aggressive async stream draining in harness scripts (`Register-ObjectEvent` / PowerShell 7 background readers) remains good practice but is no longer required to avoid the deadlock.

---

## 2. CPU and `-cuda` lighting: what the kernel mirrors, and the two known leftovers (#175, closed 2026-11-28)

The CPU path is the reference: `-cuda` must give the same lightmaps. The comparison suite (`tests/compare/run_compare_tests.ps1 -Tool vrad`, 15 maps) holds the two within 0.005 to 0.01 % of the decoded light wherever no tracked CPU-side issue stands (#172, #173), and both paths are bit-deterministic run to run (#174).

Rules of the CPU gather that the kernel (`src/raytrace/optix_kernels.cu`, `__raygen__direct_lighting`) and its host code copy on purpose. Change one side and the other must follow:

- **Packs of four.** The CPU gathers four samples at a time (`GatherSampleLightAt4Points`; for a supersampled luxel the four sky-ambient sub-positions, `SupersampleLightAtPoint`). `GatherSampleAmbientSkySSE` skips a sky direction only when none of the four faces it, so a direction a pack-mate faces still lights the other lanes' bump directions, uncounted. The kernel reads the pack-mates' normals (primary samples by index, sub-positions through the `GPU_SAMPLE_GROUPED` flags) wherever lanes can have different normals: displacements, and brush faces VRAD smooths (any two faces under 45 degrees apart that share an edge, `smoothing_threshold`).
- **The flat gate.** A sample whose flat result for a light is not above zero gets nothing on its bump directions either (`GatherSampleLightSSE`).
- **The sky-ambient threshold** is `EQUAL_EPSILON` (0.001) on both sides (`SKY_DOT_EPSILON`).
- **Bump directions per sample** on displacements and smoothed faces (`GetBumpNormalsPerSample`, the CPU's `GetBumpNormals`), normalised as `VectorNormalize` does (1e-10 added to the squared length).
- **3D skybox**: a sun or sky ray that reaches the sky is traced again in the skybox, unless the ray starts in a sky camera's area or `-noskyboxrecurse` is given (`TestLine_DoesHitSky`; `GPU_SAMPLE_NO_SKY_RECURSE`).
- **Clusters and lights**: a sample takes the lights of the cluster of its point on the face (not of the point one unit off it); a sample in no cluster takes every light (`PVSCheck`); a cluster with an empty light list gives none. The CPU's per-cluster lists are a shortcut for the stock per-sample PVS test and must stay equivalent to it.
- **Light styles**: four slots per sample, given to the lights that reach the sample in the cluster list's order.
- **Supersampling**: the passes' samples are decided once per pass, whatever the batch size (`.agents/scripts/vrad_ss_batch_check.py`); 4x4 sub-positions for everything but the sky ambient, 2x2 for it, each averaged over its own count.

Known leftovers, neither measured as a difference on any map (file an issue with the map if one shows it):

1. **A face lit by more than four light styles.** The CPU keeps four styles per face and warns; the kernel keeps four per sample or sub-position, so on such a face a supersampling sub-position can give a slot to a style the face dropped and lose one it kept.
2. **The any-hit program ignores `allowBackface` under front-face culling**, and there is no single-any-hit flag. Measured harmless on the comparison maps.

To find a new difference: compare per face and per block (flat, bump 1 to 3), not the whole-map figure; split by light (sun, sky ambient, point) and by `-noextra` and `-bounce 0`; a stock-against-ours difference that appears only with bounces is a sample-to-patch tie or a form factor, not the direct light (#178, #181, #183).

---

## 3. Where our lighting differs from the stock compiler on purpose (the owner's decision of 2026-11-28)

Where the stock `vrad.exe` computes something wrongly, correct light wins over matching its output. Four fixes (#182, #172, #180 with #183, #173) make the CPU path differ from the SDK's compiler; `-cuda` follows because the code is shared or mirrored (each item says how). The comparison tests' reference-against-CPU limits (`RefCpuLightmapThreshold` in `tests/compare/vrad_tests.psd1`) are therefore known-difference limits, with a comment per test naming the fix that moves it; the CPU-against-GPU limits stay strict. When a reference-against-CPU figure moves, check this list before suspecting the code.

1. **The near-patch form factor takes the true angle (#182).** `FormFactorPolyToDiff` (`vrad.cpp`) weighs a near patch for the patch that gathers from it (formula 81 of Dutre's compendium: for each edge, the angle between the directions to its two ends times how much the plane through them faces the gatherer). The stock code took the angle as `asin` of the length of the cross product, which is the sine, so any angle above 90 degrees came back as 180 minus itself. An edge subtends more than 90 degrees whenever the gathering patch is nearer to the edge than half its length: a small patch beside a larger one, which is every corner once the near patches are parents of the hierarchy. The angle is now `atan2` of the sine and the cosine, exact everywhere (the clamp of #181 is no longer needed: `atan2` takes a sine a few float steps over 1). Effect: 0.3 to 2.3 % more light in the first bounce on the comparison maps, up to 3.5 % of the lightmaps beside small geometry (a room with detail boxes against its walls). The transfer lists, and with them the form factors, are built on the CPU for both paths (`MakeTransfer`); the GPU only reads them, so there is no second copy of the formula to keep in step.
2. **A transparent triangle's alpha counts once per ray (#172).** With `-textureshadows`, the CPU tracer (`Trace4Rays`, `src/raytrace/raytrace.cpp`) skips a triangle it has tested already through a 256-slot table that forgets one when another with the same low bits comes along, and a triangle standing in two kd-tree leaves is then tested again: the callback took its alpha a second time and transparent prop textures cast shadows that were too dark (`validation_vrad_proptextureshadows`: 12.4 million repeated visits). The stock code has it too (the SDK's `vrad.exe` against ours: 0.0074 %). Now the tracer keeps an exact list of the transparent triangles it has already handed to the callback in the call and skips them: which of the four rays hit a triangle does not depend on the leaf it is reached from, and a later visit can only see fewer of them (the closest hit only shrinks), so skipping a triangle whole is exact. The GPU's any-hit program takes each triangle once, so the two paths now agree: CPU against GPU on that map falls from 0.0998 % to 0.0003 % of the decoded light, and the SDK reference against our CPU rises from 0.0074 % to 0.0939 % (the stock compiler's shadows are the darker ones).
3. **A patch's first-bounce light is the mean of the direct light over the patch (#180, which also ends #183).** After direct lighting each leaf patch of a face sends into the first bounce the light of its samples. The stock rule (`AddSampleToPatch`, `lightmap.cpp`) gave a sample whole to every patch whose bounds its square reached or touched, and left out a sample darker than 1 (of 255): a patch beside a hard shadow averaged its lit samples only, plus a ring of lit neighbours one luxel wide, and sent out the light of the lit floor beside it as if nothing were in shadow (2 to 3 % too much light into the first bounce on maps with hard shadows). Whether a luxel that only touched a patch's edge was taken fell on the last bit of the sample's centre, a whole luxel row at a time, differently in the stock compiler and here wherever a face is slanted (#183: 53 of 128 facet patches of the barrel map). Now `AddFaceSamplesToPatches` gives each patch the part of each sample's square that lies inside it, and a dark sample counts as light 0, so the patch's light is the mean over the patch and nothing is decided by a tie. The overlap is a polygon clip in a plane where both are polygons: on a brush face the luxel space (a patch's winding mapped there, a sample's square the box of its luxel: whole luxel coordinates, half ones with `-centersamples` or `-fast`), on a displacement its (u, v) square (`CVRADDispColl::GetPatchUVCorners`: a patch is a triangle on the vertex grid, a sample's square a cell of the lightmap grid). The patches of a face tile it, so one sample's parts add up to its area (checked on over 3,000 brush faces and the displacement hill: within 0.2 %). The patches are built on the CPU for both paths, and so is this: `-cuda` sends out the same light. Effect on the first bounce's added light (the three maps of #180, default settings): the #178 room 62,156 to 60,185 (-3.2 %), `validation_radiosity` 852,539 to 834,640 (-2.1 %), `validation_vrad_quick` 284,918 to 284,560 (-0.13 %), the figures of the issue's experiment for an axis-aligned map. On the barrel map, sliding the lightmap grid across the position where its luxel edges lie on the patch edges (the texture offset of every side from -2 to +2 texels) moved 58 and 92 of 472 patches by more than 5 % in the two steps either side of the aligned offset with the stock rule, against 2 and 8 in the steps beyond it; with the overlap rule it is 8 and 5 against 4 and 9: the tie is gone. Do not add a tolerance to a patch edge test anywhere near this code: there is no longer a test to put it in.
