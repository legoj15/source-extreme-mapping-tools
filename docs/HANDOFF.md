# Handoff, 2026-12-25 (#205, the proplm suite without dx80 VTX files)

- Only the test was wrong: `test_proplm_rebake.py` read the source model's `.dx80.vtx`, which Steam removed from Half-Life 2 Deathmatch and SDK Base 2013 MP. It now checks both VTX files of the copy, each against the source's own or the one the source has. The suite passes (7 of 7) on the default content, SDK Base 2013 MP `hl2mp` and Half-Life 2 `hl2`; a wrong triangle in either file fails it.
- VBSP's rebake is right for a model with no dx80 file: it writes the copy's from the dx90 one. 12 stock models on HL2DM (no dx80) against Half-Life 2 (both): the same 4 are rebaked on both, with every pak file but the `.dx80.vtx` byte-identical. In the Half-Life 2 content those files do differ from the dx90 ones, unlike a comment in `proplm_rebake.cpp` says; the log's counts of lower-LOD triangles are then the sum over both files.
- `proplm_rebake_ab.py` exits 1 and says so when VBSP wrote no BSP (more than about three props leave the fixture's room: a leak, which VBSP reports with exit 0).

## Delegation log
- #205: Direct, written by the orchestrator (a test and a script message; the suite on three contents and two mutants decide it). No reviewer.

# Handoff, 2026-12-25 (#206, a supersampling batch is limited to what the card holds)

- `AllocSSSubPosBuffers` also caps the batch at free GPU memory less `RayTraceOptiX::VRAM_HEADROOM_MB` (1,536 MB, now shared with the bounce buffers), 248 bytes per sub-position, not below 1M entries. On the 24 GB card: about 91M entries instead of 120M. `DownloadDirectLightingOutput` now frees the output on the card: until now the last one stayed there and counted against the next batch and the bounce buffers, whose check could refuse GPU bounces because of it.
- The issue was wrong on one point: past the card's size `cudaMalloc` does not fail under WDDM. Measured with `GPULightOutput` padded in throwaway builds, 28M sub-positions: 26 GB, both builds finish in about the same time (pass 1: 28 s uncapped, 27 s capped); 68 GB, the uncapped build had not finished pass 1 when it was stopped at 45 s, the capped one took 8 batches and 36 s for the whole run. Output identical to the unpadded build in every finished run.
- `cudaMemGetInfo` under WDDM does not count what other processes hold: with another process holding all but 2.3 GB, VRAD still read about 20 GB free (Windows paged the idle process out). The cap follows the card, not the neighbours.
- Checked: 7 fixture maps byte-identical to the build before (one with `-both`); `vrad_ss_batch_check.py` passes at 100,000 entries (its default 1,000,000 cuts nothing on `supersampling_outdoors`, which it reports as FAIL). No real map with a pass over 86M sub-positions was at hand.
- Not limited: the direct-lighting pass before supersampling allocates its output (208 bytes per lightmap sample) in one piece.

## Delegation log
- #206: Standard, written by the orchestrator (about 20 lines of code). review_single: glm-flash approve; its low (the comment on other programs) contradicts the measurement above and was not taken. reviewer (Haiku): fail, the light output left on the card before the bounce check (older than this change, traced, fixed by freeing it at the download; not re-reviewed, the finding spelled the fix out); its minors left: the host copy of the output is not part of the host sizing, a failed memory query keeps the 120M cap.

# Handoff, 2026-12-25 (#203, a failed GPU step of the lighting stops the compile)

- `CUDA_CHECK_VOID` / `OPTIX_CHECK_VOID` (`raytrace_optix.cpp`) and the uploads in `direct_lighting_gpu.cpp` call `GPULightingFailed`, which is `Error()` with the step's name: direct lighting, supersampling, `BuildScene`, the texture shadow upload and `GatherLightGPU` (not in the issue; it checked nothing). Use those macros only where no CPU fallback stands behind the call. The fallbacks are unchanged: `Initialize`, the bounce buffers, the supersampling host buffer, the visibility slots.
- Checked with a throwaway build that fails one chosen CUDA or OptiX call (every synchronous copy, allocation, clear, launch and build call of the two files, on three fixture maps; not the async copies, streams and events): the old code exited 0 with a wrong map in 20 cases, the new one in none; it stops with the BSP untouched or takes a fallback. Without a fault the BSPs are byte-identical to master's on 13 fixture maps.
- Not forced: a real shortage of VRAM, a failure in the HDR pass of `-both` (the DLL is loaded again for it, so the injector's count starts over), a failed launch of the bounce kernels.
- Trap: the texture shadow fixtures upload nothing without `-lights E:\lights_custom.rad` (as in `vrad_tests.psd1`); a run without it says "No texture shadow material entries to upload" and tests nothing.
- Follow-up filed: a supersampling batch is sized by host memory only (#206: a full batch needs about 25 GB on the GPU).

## Delegation log
- #203: Hard, written by the orchestrator (about 65 changed lines, mostly the two macros; the code had been read for the issue triage). reviewer (Haiku): pass with nits. review_fast: glm-flash approve (3 lows), shop26 (for gemini-fast, over its usage limit) request-changes on two mediums that cannot happen today: `TraceShadowBatch` has no caller in the repository, and the missing NORETURN changes nothing, since `Error()` ended the process in every forced failure, the ones under `s_Mutex` included. Lows left: `GPULightingFailed` is not marked NORETURN, the wording of one comment, `TraceShadowBatch` ignores a failed trace (no caller). review_final after the merge: glm and dgx (for gemini-deep, over its usage limit) approve; one low left: a supersampling upload with no room prints "UploadGPUSceneData: no room", the error line after it names the right step.

# Handoff, 2026-12-25 (#140, bspwalk's mirror loop skips the paths the PVS rules out)

- A (face, mirror) path is skipped when no cluster of the face is in the PVS of the mirror's clusters nor of any eye cluster that may see the mirror (`MirrorRuledOut`, `bw_vis.cpp`). The proposal on #140 (the mirror's PVS alone) is wrong: the engine draws the reflection with the player's PVS and VVIS takes structural nodraw for solid. Fixture f39 fails with it.
- fightspace3 with vis data: 408 of 450 mirrors skipped for each of the six stuck floor tiles (17589 to 17594); over all 690 faces that enter the face pass 23,664 of 311,397 paths. Faces in the PVS of an eye that sees the water gain nothing, so the full run was not repeated and still needs the mirror pairs built on the device.
- Checked: 39 fixtures with `-vischeck`, selftest, cache suite 46/46. d1_trainstation_02 is identical but has no mirror, so it says nothing here. HL2 `d1_canals_01` at `-eyespacing 16 -eyerefine 0`: tiers identical, 240 M mirror segments before, 0 after.
- Audit (throwaway build that traces only the skipped paths, the no-ray rules off): d1_canals_02 850 M segments, no sight line; d1_canals_01 2 faces, one traced: its line runs through three brushes with nodraw sides, from an eye whose PVS does not hold the face (the engine does not draw it). fightspace3 and d1_canals_01a did not finish.
- fightspace3's figures here and in the 2026-12-24/25 runs come from a compile without its content (`-game sourcetest`: 16 materials and 10 models missing, 900 reflective faces instead of 1,028). `game/bin/x64/tests/game/sourcetest_gmod` mounts it (AGENTS.md, Testing tools); recompile with it before the next run.
- Traps: d1_canals_02 and fightspace3 at `-eyespacing 64` keep every face visible with no ray, so equal tiers there prove nothing: look at `mirror_rays`.

## Delegation log
- #140 PVS gate: Hard, written by the orchestrator (about 45 lines of code; the brief would have cost more). reviewer (Haiku) pass with nits (log wording, fixed); review_fast: glm-flash approve, shop26 (for gemini-fast, out of quota) request-changes on one false finding (func_detail is world geometry after VBSP; the mutant fails f39). review_final: glm, dgx and qwen-max approve (gemini-deep out of quota). Lows left as they are: the per-mirror PVS rows are not shared (matters only far past real map sizes), and `mirror_paths_ruled_out` also counts mirrors with no eye.

# Handoff, 2026-12-25 (#204, VRAD's visibility matrix on the GPU, built once for -both)

- Rays are made on the device from patch pairs (`__raygen__patch_visibility`, one buffer slot and pipeline per worker, no global lock); the walk and the form factors stay on the host, because `MakeTransfer`'s `rsqrtss` step cannot be reproduced on the GPU. The HDR pass of `-both` takes the LDR pass's lists when a fingerprint of every input is equal. Design, exactness and times: `docs/vrad_visibility_matrix.md`.
- Owner's preset, builds in turn, no other GPU job: 303 to 197 s (first, more loaded pair 369 to 202 s); matrix 115 to 10.4 s over both passes; the lit BSPs are identical in every lump.
- Checked on the final build with `.agents/scripts/vrad_transfer_check.py` (new; bit-for-bit digest of the transfer lists): every fixture with vis data at the default slots, 0 and 1, and on the CPU path; four real BSPs with `-both`, two of them with texture shadows. `run_compare_tests.ps1 -Tool vrad -All -SkipVisualCheck`: 19 of 19, `real_coast` included.
- Known limit: a hit at exactly the ray's end counts as blocked in the slots and visible on the host-ray fallback. Three maps counted, none has such a ray.
- Not tested: a real shortage of GPU memory or RAM (only forced through `VRAD_VIS_SLOTS` and by injected faults).
- Removed: `src/utils/vrad/vismat.h` (included by nothing), `src/raytrace/optix_kernels.ptx` (stale; the build writes its own).
- #205 filed: the `proplm` suite fails on its default content since Steam removed the dx80 VTX files (all 7 tests pass on `Half-Life 2/hl2`). The other quick suites pass.
- Follow-ups: #203 also covers a failed `BuildScene` (noted there). `-gpuraybatch` is parsed and read by nothing; `vrad_rtx.redirect` applies only to the first pass of `-both`; `FlushShadowBatch` and `TraceShadowBatch` have no caller.

## Delegation log
- #204 GPU rays: Hard, `impl-opus`, one attempt, accepted; 32-patch work items and the digest by the orchestrator. `-both` reuse: Hard, `impl` (Sonnet), one attempt, accepted; redirect guard by the orchestrator. Review rounds 1 to 3: `reviewer` (pass with nits) and `review_fast` (glm-flash, shop26, deepseek-flash; gemini-fast over its usage limit each time). Real defects found and fixed: the fallback path used stale results after a failed trace, kept lists could starve the HDR pass of commit, a half-built scene passed for a built one. Round 3 left only the #203 finding. `review_final` after the merge: glm approve (5 lows) and qwen-max approve (1 low, the hedge, $0.99); dgx died on an API error, gemini-deep over its limit. No low acted on: a missing log text, a hash length and vis offsets that cannot matter for one BSP, a fixed 65 MB per worker on the no-slot path.

# Handoff, 2026-12-25 (VVIS: the merged-window flow is the default)

## Tracker
- Owner's decision: the merged-window flow (`-mergeflow` until now) is vvis's default and `-nomergeflow` selects the exact flow; `-mergeflow` is still accepted. Why: on fightspace3 with its 208 func_viscluster brushes the exact flow was stopped at 1,800 s (43,986 CPU s), the merged one takes 18.5 s (450 CPU s).
- Neither flow's result changed. Old build against new, visibility lumps byte-identical: both flows on the 38 bspwalk fixture maps and d1_trainstation_03, the merged flow on d2_coast_11 and fightspace3. Between the flows one fixture map differs (f26_seam_wall, one more pair; its walker test passes). Against Valve's vvis (`compare_vvis`): two of the three core maps byte-identical, validation_harder 14 more pairs (0.013 %), none missing.
- Suites on the final build: vvis_mergeflow, vvis_sightline, compare_vvis, lmoptimizer. Not run: the walker's other 37 fixtures and its cache suite (they read the same visibility as before), compare_vvis's production group, proplm (it does not run vvis).
- Open for the owner: whether to delete the exact flow. Recommended: keep it frozen, since it is the reference `tests/vvis_mergeflow` holds the default to and the recursion `-trace` runs; new work (`-occluders`, #192) then needs to support the merged flow only.
- `compare_harness.ps1` gives the SDK's vbsp the full `.vmf` name. A bare name fails when a folder of the path has a dot, so `compare_vvis` could never run from a worktree under `.claude`.

## Delegation log
- Standard route, written by the orchestrator (it had read all the callers already; a brief would have cost more than the change). `reviewer` (Haiku): pass with nits; a how-to in `docs/vvis_mergeflow.md` that would have compared the merged flow with itself, and missing notes for ignored options, fixed. `review_single`: glm-flash approve; the exact flow's thread check with `-occluders` was lost (both reviewers), restored; a division by zero on a portal with no area, refuted (`ComputeU0` never admits one); `-mergestates` above 65,536 can use much memory, left.

# Handoff, 2026-12-24 (VRAD: the fixes the status report recommended)

## Tracker
- #200: three costs around the GPU passes removed: the light index of each cluster-light entry comes from a hash map, not a scan of all lights; leaf ambient tests a light's distance and angle before it traces the shadow ray; the direct-lighting output buffer is cleared on the device. Output byte-identical to the build before (every lump) on d1_trainstation_02 with 30,914 lights and on the owner's preset (`-both -final`, 5,980 lights). 30,914 lights: 417 s to 284 s (light index 91 to 5 s, leaf ambient 119 to 65 s). Preset, LDR pass, with a bspwalk run on the same GPU beside both legs: 250 s to 222 s, process CPU time 2,394 to 1,337 s; quiet-box figure from the throwaway build the day before: 210 to 171 s.
- #202: static prop patches (`-StaticPropBounce`, `-StaticPropBouncePrecise`) are lit at the centres of an n x n split of each triangle, not at points from the shared `RandomFloat()` stream. Two compiles are identical now and CPU equals GPU (0.0000 %; before: 0.36 to 0.51 % between runs of one leg, 3.6 to 4.1 % CPU against GPU). Level checked against a build with 16 times the points: 0.14 % away, the old CPU runs 1.0 to 1.1 %, the old GPU runs 4.7 to 4.8 % (threads raced in the generator, so its numbers were not even uniform).
- #201: new comparison tests `hdr_props`, `prop_bounce` and `real_coast` (Half-Life 2's shipped d2_coast_11, `-both`, no stock reference: vrad.exe refuses its static prop version). `image_compare.py lightmaps` reads the LDR and the HDR pass, and fails two files with no light. Manifest keys `SourceBsp`, `OurArgs`, `NoReference`. The reference cache is keyed per test, since two tests now share validation_props.
- #203 filed (found in review, older than this work): a CUDA failure in direct lighting is only a warning and uninitialised memory is applied as light.
- Next for VRAD speed: the visibility matrix (a third of the preset's time; every thread queues for one lock around the ray batches) onto the GPU, computed once for `-both`.

## Delegation log
- #200, #202: Hard route by the timing and silent-maths triggers; written by the orchestrator (each under 30 lines, #200 measured in a throwaway build the day before). #201: Standard, orchestrator (harness edits, thresholds need live runs). reviewer (Haiku): fail, the shared reference cache of props and hdr_props, a real bug, fixed. review_fast: shop26 approve (standing in for gemini-fast, over its usage limit), glm-flash request changes for the same cache bug; lows adjudicated (#203 filed). Round 2 on the harness fixes: shop26 comment, glm-flash approve, reviewer (Haiku) fail on a reference hash left by an interrupted run (already fixed from glm-flash's finding; the last edits after that round are that one-line removal, a table placeholder and where the no-light check sits, checked by the orchestrator). The glm-flash worker of round 1 killed every python.exe on the box by name; logged in the agent complaints. Full comparison suite: 19 of 19.

# Handoff, 2026-12-04 (every open issue but #97 and #150 evaluated and acted on; in progress)

Scout notes, evaluations, briefs and results are in the session scratchpad (`%TEMP%\claude\s88920680145\scratchpad`: `scout_N.md`, `eval_N.md`, `brief_N.md`, `result_N.md`); worktrees under its `wt\`.

## Tracker
- #197 fixed (73b8547e, da0d69ca): `|all_source_engine_paths|` resolved only against the -game parent, so a sourcemod got no hl2 VPK and no surface properties, and `EmitPhysCollision` passed a null name to `WriteIntKey`. The token now takes the first base under which the path exists (old base, the gameinfo's SteamAppId install, base dir); `gameinfo_search.py` follows. club.vmf is lump-identical to stock; background01 compiles with stock's physics lumps. Only vbsp was rebuilt in `game/bin/x64`: the other tools get the search-path change at their next build.
- Owner decisions (2026-12-04): #192 stays open, the goal is `-occluders` on by default with an opt-out once its soundness is proven, not sampled (next: design the proof). #160 item 4 now, #144 waits on it (link reversed). #99 unlinked from #97, hint-headroom measurement first. #139 parked with a reopen trigger. #140 rerun on shop26. #196: exhaustive confirmation, no cost ceiling, never sampled. #195: lattice density in thin leaves plus corners; proof = tier diff with zero clear rays plus traces of the named faces; waits on #196.
- #140: shop26's GPU had 31.2 of 32.6 GB in use (the review lane's model) on 2026-12-04; the owner then chose this box. Not started: it needs the GPU free of other bspwalk runs and of the owner's Lambda Wars and Godot editor, and should run on master after #176 lands (it then also measures #176's setup cost on fightspace3's 1,686 one-way occluders).
- #99 measured (`docs/hint_headroom.md`, `blockgrid_sweep.py --strip-hints`): mapper hints buy 6-22 % on 5 of 13 Valve maps, nothing on 7. Next step is an opt-in pre-BSP corner-hint pass that must match the hand hints on those 5; noted on the issue, unclaimed.
- #196 measured (`claude/issue-196`, c3c5a4e4; `BSPWALK_PAIRSTATS=1` counter): exhaustive pairing is 0.59-0.78x the pairs `-eyeconfirm 256` traces on d1 and no face holds over 1.8 % of them, so brute force, no shaft culling. Projected about 3,900 s against 577 s on master at 8u, bound by the CPU re-check of GPU-clear pairs, which #176 cuts about 11x: re-project on the #176 build before briefing. The 16 witness faces of the issue exist only with the #195 change. `-eyeconfirm 256` is not exhaustive for faces with 129-256 samples.
- #176 item 1 implemented (`claude/issue-176`): d1 CPU re-check pairs 237M to 21M, whole run 1,292 s to 967 s (2,022 s to 667 s at `-eyespacing 4`), tiers identical, 134M dropped pairs audited with 0 free. Setup 1 s to 44-125 s on d1 under load; the fixture suite's time is unchanged (267 s against 282 s side by side). Item 2 (the arc kernel's binned tiles, now the largest CPU cost at 4u) not started.
- #198 filed: the winding chop snaps a split coordinate to the plane distance for a non-axial normal with a component of exactly 1.
- #176 item 1 merged (c3fa8ded, follow-up b3ab42af: sides are cut into cells only when the sweep kernel runs). Issue stays open for item 2.
- #160 item 4 merged (86b611ad): rule 1 only (a dropped plane that bounds the vertices is kept). The vertex-box planes of the first design cut up to 28.4 u of real region on d1 and were removed. 388 of 54,713 d1 pieces still loose (449 before); items 1 to 3 open; #144 no longer waits on #160, still on #176 and #140.
- #196 merged (973ab1b8 and the commits around it): tier B pairs every candidate eye with every confirm sample on every path; `-eyeconfirm` is accepted and ignored. On the 28,216-face d1 the tiers equal master's (the issue's 16 faces are hidden only with the #195 change; with #195 plus this all 16 are seen, 36 faces go visible, none newly hides). Cost, measured, replacing the projection above: vis 161 s to 413 s on that map, 119 s to 1,001 s on the 9,774-face map, the fixture suite about 2 min to 13-15 min. The binned tiles' confirmation still goes through the arc kernel: sending it through the sweep kernel is the cost follow-up (with #176 item 2). `-vischeck` compares only the first 24 samples per eye.
- #192: proof design in `docs/vvis_occluders_proof/design_192.md`. The present test cannot be the proof (the flow's windows are not supersets of the sight lines); the route is an exact pair prover in vvis that restores what it cannot prove. Step 1 done: `engine_facts.md` and `engine_facts_verified.md` in that folder (26 facts against SDK 2013 MP x64 engine.dll and HL2DM client.dll / server.dll, 25 re-derived by a verifier; hand-read disassembly, REA could not decompile here). What changes the design: the near plane is 6.0 in vehicles, not 7.0, and 2.0 in the 3D skybox; HL2DM never clamps fov_desired; a NaN plane distance skips a leaf face; node faces are front-only with no epsilon while the shadow-depth walk draws both sides; reflection, refraction and glass views reuse the main view's marks (bent paths); the 3D skybox marks vis from the fixed sky_camera origin; server transmit, sounds, temp entities and NPC code read the rows too. Next: step 2 (model fixes); five owner decisions in section 8 of the design.
- #195 is unblocked by #196: rebase `claude/issue-195`, proof = tier diff with zero clear rays plus traces of the named faces.

## Delegation log
- scout (Haiku) x10 then Opus evaluator x10 (workflow): one per open issue. The #197 scout missed the content-mount difference between our log and stock's; the evaluator caught it.
- #197: orchestrator (debugging by reproduction under cdb, then a fix of about 60 lines on a diagnosis in hand; not started at `implement_single` for that reason). reviewer (Haiku): pass with nits, found the Python mirror and the no-`-game` order. review_fast x2 (shop26 + glm-flash): approve both rounds, lows only.
- #176: impl-opus from the start (subsystem-scale, soundness-critical, iterates against GPU runs).
- #196 measurement, #99 measurement: impl (Sonnet) from the start (measuring against live runs).
- #160: implement_single (glm-5.3, no_build) through tpr-courier. The apply-check's failure was the brief's: the worktree had only bspwalk built, the fixtures need vbsp_lmo. reviewer (Haiku): fail, the new selftest case passed on the old code; orchestrator replaced it with the reviewer's eight planes. review_fast (shop26 approve, deepseek-flash request changes: duplicate-plane test, counter, tautological checks). impl (Sonnet) investigating the sample loss and those findings (second tier because it measures on live d1 runs).
- #99: impl measurement and script; reviewer (Haiku) fail then fixed by the orchestrator (under 30 lines each); review_fast x2 approve.
- #176: reviewer (Haiku) pass with nits, fixed by the orchestrator; review_fast (glm-flash approve, deepseek-flash comment standing in for a full shop26; its medium had the run-window region's direction backwards, checked in the code). review_final (glm-5.3 approve, dgx comment, kimi hedge request changes): no soundness finding; the CPU-path setup cost all three raised is fixed in b3ab42af; kimi's audit-overflow medium cannot occur (a piece's pairs stay under the cap) but the fallback was made unconditional.
- #160 rounds 2 and 3: impl removed the unsound box path on d1 evidence. reviewer (Haiku) fail on the test only (h5e rests on the #198 snap); review_fast round 2 (deepseek-flash comment, shop26 full), round 3 (shop26 approve, deepseek-flash request changes on the test and comments). Orchestrator fixes each round (h5f, normalised twin test, comments); adjudicated after round three; final sha verified on master (suites, d1 tiers identical).
- #196 implementation: impl-opus from the start (soundness-critical, iterates against GPU runs, host and device in step); reviewer (Haiku) pass with nits; review_fast (shop26 approve, glm-flash approve, lows). Rebased onto #176/#160 by the orchestrator, suites and the d1 tiers rerun on the rebased build.
- #192 design: three Opus designs, three Opus refutations, one synthesis (workflow). Engine-facts audit: impl-opus with REA, one Opus verifier per fact (workflow): the verifiers corrected four facts (F1, F19, F20, F24) and located three functions the audit said were not in the binary (displacement leaf builder, DrawOneMonitor, the leaf box loaders).
- #192 step 2 (model fixes 2a to 2d, branch `claude/issue-192-step2`): impl-opus from the start, one agent per step in sequence (soundness-critical, iterates against live vvis runs and the checker), Haiku gate after (workflow, in flight).
- #195 implementation (branch `claude/issue-195-impl`): workflow in flight.
- #176 item 2 (2026-12-24, branch `claude/musing-dhawan-d04a1d`, 500ed9a5): Hard route, impl (Sonnet) from the start, no escalation; 608 lines against a 400 budget. reviewer (Haiku) pass with nits; review_fast (glm-flash approve, shop26 approve standing in for gemini-fast, out of quota). Orchestrator: comments and docs from the findings, d1 tiers identical at both spacings, three suites pass. d1 vis interleaved: master 353 and 405 s, new 287 and 177 s on a loaded box. Merged 2026-12-25 onto the #140 PVS gate (565f48ce; one conflict, in the docs). Together: selftest 265, 39 fixtures with `-vischeck`, cache suite 46/46, tiers identical on d1 and d1_canals_01; d1 at the defaults, builds in turn, no other compiler: 260.7 and 259.9 s before, 202.1 and 172.8 s after. review_final: glm and qwen-max approve (gemini-deep out of quota, dgx overtime); one stale comment fixed. A slot upload that fails still prints a CUDA line per face (left).
- #140 fightspace3 run (2026-12-24, measurement, orchestrator): stopped at the 6 h limit, still in level 0. Direct sweep 9,239 s (GPU bound, 45.2 T pairs), mirror loop about 12,120 s and unfinished (CPU-built pairs through the one-lock arc kernel; the per-eye window test is already in and regeneration is not the cost). None of the issue's decision branches fits; proposed: mirror pairs built on the device, and a rerun on a copy with vis data. Numbers on #140.
- #140 fightspace3 rerun with vis data (2026-12-25, measurement, orchestrator): VBSP 14 s, VVIS 18.5 s with the merged-window flow (exact flow killed at 30 min). bspwalk stopped at the 6 h limit again, in level 0: direct sweep 6,387 s, mirror loop about 15,000 s, 6 of 103 faces left. New: the mirror loop never asks whether a mirror's clusters can see the face; for six long-running faces 408 of 450 mirrors are ruled out by the PVS. Proposed on #140: that PVS gate first, then mirror pairs on the device.

# Handoff, 2026-11-26 (issue campaign: organize every open issue and act on it; in progress)

The session's goal: every open issue organized and acted on. Briefs, scout notes and results are in the session scratchpad (`%TEMP%\claude\ff733e34cc562fa0\05fa8c20-...\scratchpad`: `brief_*.md`, `scout_*.md`, `result_*.md`); worktrees under its `wt\`.

## Tracker
- Linked: #64 under #54; #99 waits on #97; #139 waits on #164 and #115. #160 cut down to its items 2 and 4 (item 1 is #163, item 3 is in #164) and retitled.
- Closed with the owner's decisions (2026-11-26): #122 (leave VBSP as is), #100 (visclusters optional, as documented), #159 (keep the two compare steps), #15 (done-when met). #145 closed without a decision: #146 had already made VRAD read the dx90 VTX first, so the lower LODs lit are the ones the engine draws.
- Decided, work open: #162 (both light-budget passes use every texlight side), #161 (pass/fail on decoded light, thresholds recalibrated), #138 (remove `-eyemaxsamples`), #166 (keep the dead view; trace the stair eyes), #64 (the agent may run Garry's Mod for the regression check).
- #150 stays parked by the owner (an idea for a unified build system). #165: the owner does not accept the ladder-dismount explanation; wants the 3D trace (`bspwalk_view.py`) of the face reported as not visible and proof that a dismount-seeded eye sees it. No seeding change.
- Filed: #165, #166 (the two open questions of the #15 Hammer pass).
- Pushing: the owner chose "push as work lands" for this campaign.

## Delegation log
- scout (Haiku) x6: #90 facts; proplm (#145/#64/#54); bspwalk re-check (#163/#164/#160); tooling (#138/#15/#161/#162/#149/#97); bw_eyes (#142/#144/#38/#160); bw_vis and VBSP (#149/#50/#140/#115/#77/#101). Accurate where checked (LoadVTXFile, the README build line, the #90 baseline).
- #90: ladder-implement, implement_single glm-5.3 (`no_build`, full repository snapshot): passed at the first attempt (host build and both compiles). reviewer (Haiku): fail, one major it had run (the loader leaves error 127 behind, so a missing DLL was reported as 127) and two small ones; fixed by the orchestrator (review-fix size: the error path asks LoadLibraryA again; four cases run on a rebuilt vbsp). The ladder's own lab review failed to launch (snapshot of the built worktree, 960 s). review_fast from an extract on 1610a3b7: deepseek-flash approve, two lows (one taken: the fallback line's wording, 8d67c303), shop26 lane_busy. review_fast on 8d67c303: shop26 and glm-flash approve, no findings. Committed 1610a3b7, 8d67c303. The main checkout's binaries are not rebuilt yet.
- #97 first step (`experiments/prtvis/areaportal_candidates.py`), #138, #162 items 1-2: ladder-implement. implement_single glm-5.3 ended `launch_failed` on all three (the full snapshot did not unpack in 960 s; not a failed attempt), so each went to `impl` (Sonnet).
- `.agents/scripts/ladder_extract.sh` (so the container tier and the reviews run from an extract and the host check still builds in a real worktree): `impl` (Sonnet); started there because it is iterated against real worktrees and the MSVC build.
- #121 (float against double vvis timing on Server1): `impl` (Sonnet). Started there, not at implement_single: a measurement on Server1, nothing a container can run.
- #163, #164, #77 status: `impl-opus`. Started there: every part needs live GPU runs of bspwalk on a 345 MB BSP.

## Later the same day
- Closed and pushed: #90, #121 (Server1: the double flow on master is 5 to 7.5 % faster than the last float flow on three maps, outside same-build noise; not bisected), #162 (40e9bcd2), #138 (4c9cb230). On master, pushed: the #97 first step (453f3dd4, d162b0d1) and `.agents/scripts/ladder_extract.sh` (e377d274).
- On master, not pushed yet (reviews of the last fix commits were still running): e190c770 (ladder_extract state file, candidates nits), 07850de4 and 9739b351 (#168), e74b1f65 (docs for #135, closes it).
- #135 answered: the vvis time split is the number of portal chains the exact flow follows (a lattice of BSP cuts across an open space when a grid line stops stopping them); `-mergeflow` is flat; d2_coast_11 is the same plus a one-thread tail, filed as #169. Summary in `docs/vbsp_block_grid.md`.
- Filed: #167 (the auto-compile baseline fit still narrows the texlight sides), #168 (the load-sensitive timeout test, fixed), #169 (idle vvis threads while the last portal finishes).
- **The main checkout's binaries are stale**: #90 (every tool through filesystem_init) and #138 (bspwalk) are in the source but `game/bin/x64` was not rebuilt, because agents were running tools from it. Rebuild and run `run_suites.sh` once nothing uses it.
- **The whole-repository snapshot is not usable for the container tier or the reviews**: one implement_single launch worked, three failed (`launch_failed`, 960 s unpack), and every review launched from a worktree failed the same way. From an extract everything launches in seconds: `ladder_extract.sh make` for implement runs (Python-only changes can go through `ladder-implement` with the extract as `repo`; C++ ones need `build` and `run` outside the workflow, its 260 s command limit is too short), `review_extract.sh` for reviews. Pass `review: false` to `ladder-implement` for a non-extract repo.
- Server1: C: has about 2 GB free and a stray `msdt.exe` holds one CPU since 2026-11-13 (told to the owner, not touched). Leftovers there: `C:\Dev\semt\timing121`, `C:\Dev\semt\issue135`.
- Delegations since the list above:
  - #97, #138, #162 through `impl` (Sonnet) after the launch failures: each passed at the first attempt. Haiku reviewer: #97 pass with nits, #138 pass with nits, #162 fail on brief compliance only (new tests stop on a missing name on the old code; the implementer had run six mutants instead, each failing on a wrong value: accepted). Third-party from extracts: #162 glm-flash approve (shop26 timed out after 20 passing checks of its own); #138 glm-flash approve; #97 script and the helper: deepseek-flash and glm-flash both request-changes in round 1 (the pair search dropped candidates past a cap and printed the rest as the total; both ran it), fixed by the orchestrator; round 2 glm-flash approve, deepseek-flash request-changes on the orchestrator's own helper fix (apply state inferred from `git apply --check`, fooled by a repeated block; it ran both cases), fixed with a state file; round 3 running.
  - #121: `impl` (Sonnet), one attempt, complete and careful (interleaved rounds, same-build spread, load recorded).
  - #135: `impl-opus`, one attempt: cause found with a causal check, no fix forced.
  - #168: `impl` (Sonnet), one attempt (process-list observation with a mutation proof). Haiku pass with nits, glm-flash approve (it ran the POSIX branch on Linux); the shared cleanup point fixed by the orchestrator, re-reviewed clean.
  - `ladder_extract.sh`: `impl` (Sonnet), one attempt, six acceptance steps.
  - #167 and the #97 second step (collapse nested cuts, volume weights): `ladder-implement` from extracts, implement_single glm-5.3 (both launched).
  - #169: `impl-opus` on Server1 (a concurrency change in the flow that must keep the PVS byte-identical).
  - #163, #164, #77 status: `impl-opus`, still running (two commits in `wt/bw163` so far).

## After the usage limit reset (15:00)
The Anthropic weekly limit stopped three things mid-run in the morning (the bspwalk re-check agent, #169's agent, and the #167 fix round's couriers); the owner said "Try again" after the reset. Both agents were resumed with SendMessage and finished; the container run of the #167 fix had completed on its own and was applied with `apply-check` by hand.
- Closed and pushed since: #135, #168, #167 (a891faab, 7dd2753a), #169 (cc6372c9: d2_coast_11 887 s to 595 s on Server1, vis lump byte-identical), #163 (measured: the re-check is cheap and inherent, the ray step came from the eye changes), #164 (6d9ee20c, 50f4b779, dfc51d94), #165 (the dismount explanation disproved by a scratch build with dismount seeding off: identical reach and tiers on d1). The #97 second step is pushed (81efe603, 8cd4224c, 64264d3c: one row per chokepoint, volume weights).
- On master, not pushed: 667fd4e4 (#101, `vbsp_lmo -reportdetail`; a review fix round is with its implementer: a brush-free grid cell hides a sealing wall from the void test), a03cdbef (#164 comment wording).
- The main checkout was rebuilt at dfc51d94 and all seven suites pass (`tests/out/logs/20261126_160337_suites`). It does not have #101 yet.
- Filed: #170 (vvis threads that wait spin while other portals have work).
- **bspwalk no longer finishes fightspace3** (87 minutes and counting on master against 469 s before e2ab4662, in `SweepThroughMirror`): #140's capped-mirror path is now reached. An agent is on it (`wt/bw140`).
- 3D trace page for the owner: `game/bin/x64/tests/out/trace_view/d1_trainstation_02_traces.html` (sent). Face 1160 of #77 is kept by one eye 210u in the air in a fall-column envelope, so #77 now waits on #38; the #166 stair faces are all seen from nodes a few walk steps from the player start (the owner judges from the page whether those nodes are behind the stairs).
- Running when this was written: #101 fix round (`impl`, resumed), #170 (`impl-opus`, Server1), #140 with #50's measurement (`impl-opus`, `wt/bw140`, owns GPU timing), #38 (`impl-opus`, `wt/bw38`).
- Not started: #161 (decided: decoded-light metric; needs GPU VRAD runs), #64 (the GMod check, allowed), #158 (the sweep), #102 and #98 (measurements), #149, #142, #144, #160, #115, #141, #54 (closes with #64).
- Delegations since the list above:
  - #167: implement_single glm-5.3 from an extract, passed at the first attempt (the first container success through `ladder_extract.sh make`); Haiku fail and dgx comment on the same gap (the baseline cache did not replay the fit's raise); fix round again implement_single glm-5.3 from the worktree, passed; Haiku pass with nits (three fixed by the orchestrator), deepseek-flash comment, shop26 approve, glm-flash approve on the fix.
  - #97 second step: implement_single glm-5.3 from an extract, passed; dgx request-changes, Haiku fail (the volume filter judged the side with fewer clusters, a truncated BSP crashed), glm-flash approve (discounted, GLM wrote it), deepseek-flash request-changes in round 3 (any-member folding chained a whole hall). Fixes by the orchestrator; the fold rule went head-only, then any-member, then back to head-only with the midpoint case added: two reviewers wanted opposite things and round 3 was adjudicated.
  - #169: `impl-opus`, one attempt after the resume. Haiku pass with nits; glm-flash approve (it modelled the protocol under 190k random schedules).
  - #163/#164/#77 status: `impl-opus`, one attempt after the resume. Haiku pass with wording nits (fixed), glm-flash approve.
  - #101: `impl` (Sonnet), one attempt; it would not commit (its rules say the orchestrator commits). Haiku fail on the void test; glm-flash approve with two wording points.
  - Reviews: shop26 was `lane_busy` on nearly every launch (another session's work), so most second opinions came from glm-flash or deepseek-flash.

## Evening (17:00 on)
The lines above that say "not pushed", "running" and "not started" are superseded by this section.
- Closed and pushed: #101 (667fd4e4, 1100ee0f), #170 (a83364bc, e742f6bd: a waiting vvis thread runs an earlier portal's branches; d2_coast_11 562 s to 508 s on Server1, vis lump byte-identical on five maps), #50 (the mirror status pass is 1.4 s on fightspace3 with vis data; its old numbers were for removed code).
- #97, engine side answered from the SDK source (scout): a generated areaportal needs its own func_areaportal entity (the game opens a portal number only from an entity, and tells clients an unowned number is closed), and the game's limit is 191 areaportals per map, the mapper's own included (192 bits indexed by portal number, numbers from 1, a server Error on an open one numbered 192 or higher). Pushed (bb542aa6, cfaa21c6): VBSP warns at 192 and up, also under `-onlyents`; `EmitAreaPortals` no longer writes past `dareaportals[]` (it had no bound) or `dareas[]` (an old off-by-one: 256 areas were let through); `areaportal_candidates.py` budgets against 191 and 255. Still open on #97: the owner's look at the two candidate VMFs, and the in-game cost per always-open areaportal (not in the SDK source: engine code).
- #161, first half pushed (e0b37947, cfaa21c6): `image_compare.py lightmaps` judges the share of decoded light that differs; a face lit in one file only, at another size, with other light styles, or missing, fails outright; `--worst N` lists the faces carrying the difference. **The `LightmapThreshold` values in `vrad_tests.psd1` are still the byte-era ones** (the new figure reads about 4.5 times lower, so the tests are looser until recalibrated). `tests/compare/vrad_noise_floor.ps1` (new) measures the noise floors to set them from.
- **fightspace3: the 469 s was a bug, and two sweeps keep bspwalk from finishing it** (`result_140.md`). Before e2ab4662, runaway eye pieces left two eye clusters without samples and 589 faces went to `no_eye` untested; #137 fixed that, so those faces are now tested for real. (a) The direct candidate sweep re-tests about 1.2e8 kernel-clear pairs per block against the one-way occluders on the CPU: about 2.6 h projected without vis data, 1.7 h with. That is #141, in work (`wt/bw141`): a device-side filter that drops only pairs the CPU re-test certainly blocks. (b) The sweep through a capped mirror walks each mirror's 88M or 176M candidates once per (face, mirror) pair, 66,150 pairs, about 6.5 h projected; #140's planned tile-major count pass would not help. In work (`wt/bw140`): enumerate only the eye tiles whose mirror image can reach the face through the mirror's polygon, hash base kept. Any fightspace3 time or tier from before e2ab4662 is not a baseline.
- #38 on master (741c9521, ccc29342): each launch floods the empty world leaves its fall can reach and a raised column stops at the highest flooded leaf over its node; fixture f32 (a ledge and a block behind a tall wall, with and without a slot). On d1 it lowers 854 of 22,930 raised columns, hides no face that was visible, and face 1159 turns visible (a sample landing moved; a real sight line). **Face 1160 of #77 is still visible**: its column comes from #77's own slide launch rule (slide nodes of prop convex 2253 launched from their bottom at z 185.67, above the slide top at 170.74), with open air to the street. #77 needs the 3D trace of that launch before any rule change (noted on the issue).
- **The VRAD comparison was two-way, not three-way**: the harness looked for the SDK's `vrad.exe` in `game/bin/x64`, where nothing puts it, and skipped the reference leg with one log line; and two tests passed `-avx2`, which the stock `vrad.exe` rejects (in our build it only changes the banner: #171). Fixed and pushed (0d5b2d8a to c3300fed): the reference is the SDK install's own binary run from its folder; each cache follows the binary that made its result. The vvis comparison tests have not been run on the changed harness yet.
- `image_compare.py lightmaps` (8cb184ae) matches lightmaps by light style (the reference and our CPU store the same two named lights in the other order on 494 faces of the named-lights map) and compares the bump lightmaps too (they were never looked at). `vrad_noise_floor.ps1 -CompareOnly` rebuilds the table from the last run's BSPs.
- **The nine tests, measured** (`tests/out/vrad_noise_floor/noise_floor.csv`; percent of decoded light; CPU noise / GPU noise / reference vs CPU / CPU vs GPU): full 0 / 0 / 0 / 0.0006; gridlines 0 / 0 / 0.0005 / 0.0008; named_lights 0.0002 / 0.0009 / 0.0004 / 0.038; props 0.004 / 0.004 / 0.030 / **0.51**; props_textureshadows 0.0007 / 0 / 0.0074 / **0.21**; quick 0.009 / 0.002 / 0.011 / 0.045; radiosity 0.002 / 0.004 / 0.016 / **0.19**; supersampling_indoors 0.004 / 0.002 / 0.005 / 0.013; supersampling_outdoors 0.0002 / 0.0007 / 0.002 / 0.020. Our CPU build matches the stock one to about noise except on props and radiosity (about 7 times noise); the GPU path deviates far more on props (the only `-final` test), texture shadows and bounce than on quick. The agent on #161's second half has this table.
- **#161's second half is pushed** (cac17c73 to 2c505fe3, six GPU-side commits, then a review round 1176ff96 to 581a7f37; `result_161.md`). CPU against GPU, before to after: quick 0.045 to 0.004-0.011 (the CPU's own noise is 0.008), props 0.51 to 0.09, props_textureshadows 0.21 to 0.10, radiosity 0.19 to 0.04-0.05, named_lights 0.038 to 0.030, the rest at or under noise; reference against CPU unchanged. Causes: GPU supersampling mixed the sun and sky-ambient sub-samples; its sky directions were one Halton index off the CPU's; its sun and sky rays started 0.03125 above the sample; it kept 162 sky directions under `-final`; with `-noextra` it built patch lights twice. Left, each filed: #172 (a CPU bug in stock code: a transparent triangle's alpha is counted more than once per ray, all of props_textureshadows' 0.10), #173 (the CPU's ray-triangle edge test moves with the compiled arithmetic under `/fp:fast`: an equivalent code change shifts the CPU result by 0.05 to 0.13 %, more than what is left between CPU and GPU), #174 (two uninitialised reads on the supersampling path, suspects for the CPU's noise), #175 (other known GPU deviations, none measured yet). **Build trap:** `vrad_dll` does not relink when only `raytrace.lib` changes: delete the dll and exe first. The review round fixed supersampling on faces with several light styles (the pass state was per face, not per style): named_lights went from 0.030 to 0.003-0.005, the CPU's noise; also the sun jitter with fewer than 30 sky directions and a sky count of zero. Haiku pass with nits, glm-flash approve.
- **#140's window cull is pushed** (a8a70d72, selftest fix 293c24de; `result_140.md` Part 2): per-call old-against-new identity on 1,382 fightspace3 calls and three fixtures, mean call 11.4 s to 1.3 s, the mirror step projected at about 2.5 h instead of 6.5 h. glm-flash approve (it fuzzed the skip logic on 26,400 scenes); Haiku failed the first selftest (it re-implemented the sweep); the fix makes the selftest drive the production sweep through one shared helper, nine mutants fail it, Haiku pass. #140 stays open after that for a per-eye window test before pairing and a full fightspace3 run.
- **Lightmap thresholds are recalibrated and pushed** (70cc544a): `vrad_tests.psd1` has `RefCpuLightmapThreshold` and `CpuGpuLightmapThreshold` per test, in percent of decoded light, from three sets of two runs of `vrad_noise_floor.ps1` on the build with #161's fixes. Where the builds agree within noise the limit is about three times the largest figure seen (floor 0.005); on three CPU-vs-GPU rows a known difference stands and the limit is its figure plus a margin, with the issue: props 0.15 (#175), props_textureshadows 0.15 (#172), radiosity 0.10 (#173). The owner had chosen noise-floor thresholds; this is one step away from that (a strict noise floor would turn those three rows red and stop catching regressions on them): told to the owner, no answer yet. A run of all nine tests against the new limits was in progress when this was written (`tests/out/compare_vrad_all_recal.log`).
- **#141 is pushed and closed** (2d11af63, selftest fix 21bebe81; `result_141.md`): the sweep kernel drops a clear pair when a double-precision test proves the CPU re-test would block it through a one-way side proven sure on the host. fightspace3's 63 sweep blocks: 623 s, against 1,777 s for the first 8 before. d1 tiers identical; 93.6 million dropped pairs re-tested on the CPU, none free; d1 at `-eyespacing 4` 1,741 s to 518 s. Haiku failed the first selftest (a copy of the CPU rule), passed the fix (a hand-built map through the production tables, eight mutants fail); glm-flash approve. Follow-up filed as #176 (partly covered sides, the unfiltered binned-tile step, 740 MB more peak memory at fine spacing).
- **fightspace3 end to end is running** on master with #38, #140 and #141 (started 01:45, `timeout 14400`): log `scratchpad/e141/runs/fs_full_m/log.txt`, exit code and wall time in `rc.txt` beside it. The mirror step is expected to dominate (about 2.5 h projected); #140 stays open for a per-eye window test before pairing.
- Running when this was written (02:40): that fightspace3 run, the nine-test VRAD comparison, and a third wave of agents in their own worktrees: #142 (`impl-opus`, `wt/bw142`: the eye tile generator's per-thread scratch; `bw_eyes.cpp`, `bw_eyestore.*`), #149 (`impl-opus`, `wt/bw149`: the cubemap-only face class, its paint and the optimizer's low-priority group; `bw_vis.cpp` and the Python optimizer), #174 with #171 (`impl`, `wt/vrad174`: the two uninitialised reads with a before-and-after noise measurement, and the `-avx2` option kept but made honest). Briefs `brief_142.md`, `brief_149.md`, `brief_174.md`; results will be `result_142.md`, `result_149.md`, `result_174.md`. All three started at `impl` or above because every check is a live build and a GPU run on real maps.
- Not started: #64 (the GMod check, allowed; closes #54 with it), #158, #102, #98, #149 (the fan and face pass: free to start now that #140 and #141 are in), #142, #144, #160, #115, #171 (the dead `-avx2` option), #174 (two uninitialised reads, suspects for the CPU's noise: a small fix plus a measurement), #175, #176. Need the owner: #172 and #173 (each makes our CPU path differ from the stock reference on purpose), #77 (the slide launch height behind face 1160: wants the 3D trace first), #97 (the candidate VMFs), #166.
- The main checkout: vbsp (areaportal guards), vvis (#170; its two suites and `compare_vvis` pass) and vrad (all of #161; 01:24) are rebuilt. bspwalk was rebuilt at 2d11af63 (00:01; the three bspwalk suites pass with #38, #140 and #141 together) and lacks only 21bebe81 (the selftest and the filter's free): rebuild it and run all suites once the fightspace3 run and the comparison are done.
- Delegations since the list above:
  - #101 fix round: `impl` (Sonnet), resumed with SendMessage: fixed the void test (a brush-free grid cell). Pushed.
  - #170: `impl-opus` on Server1, one attempt (started there: a concurrency change that must keep the PVS byte-identical, measured on another machine). Haiku pass with one comment nit (fixed); glm-flash approve, no findings (it modelled the scheduling under about 3,400 schedules); shop26 `lane_busy`.
  - #140 with #50: `impl-opus`, one attempt: stopped after the measurement, as briefed, because the cause was not the one the brief assumed. No code. Resumed with SendMessage for the fix it proposed.
  - scout (Haiku), engine areaportal requirements: accurate where checked (the 192-bit array, the unbounded lump write); it also found the lump bound.
  - Areaportal guards and the decoded-light verdict: the orchestrator (a decided swap of one figure and two guards; about 60 changed lines over three files, more than the 30-line rule allows: should have been one implement_single run). Haiku fail in round 1 (a face-count mismatch passed as identical: it ran it; `-onlyents` skipped the warning; the area limit's old off-by-one), shop26 and glm-flash approve with the face-count point as a low; fixed; Haiku pass and glm-flash approve on the fix (one low taken: the script's area limit is 255).
  - `vrad_noise_floor.ps1`: implement_single glm-5.3 from an extract (`no_build`; the container has no VRAD), passed its own mock run.
  - scout (Haiku), #161 worst faces: good notes (per-luxel grids, both code paths side by side); wrote no file until told again (logged in Agent Complaints).
  - #141 and #161's second half: `impl-opus` from the start (GPU kernels and live GPU runs; nothing a container can build or run).
  - #161's second half: `impl-opus`, one attempt, about five hours: per-luxel dumps from both paths, one commit per cause, scratch probes kept out. It corrected the scout (the CPU's Halton set starts at index 2, not 1) and found the CPU bug behind #172 with a counting probe.
  - #140's fix: `impl-opus`, resumed; it stopped once when the measurement contradicted the brief (correct), then implemented its own proposal. The Haiku reviewer's FAIL on the selftest is a fair catch: a mutant in the production sweep passes it.
  - #38: `impl-opus`, one attempt (started there: every check is a live GPU run of bspwalk on a real map). Haiku pass with nits (fixed by the orchestrator); glm-flash approve with one low (answered from the VBSP source, no change); shop26 request-changes on a static claim that door volumes are solid leaves of the world tree, disproved by a probe of d1 (all ten doors in air leaves).
  - Reference-leg fix, `-avx2` removal, style-matched and bump-inclusive comparison, `-CompareOnly`: the orchestrator, as review-fix-sized changes on the scripts in hand (the style and bump change is about 35 lines: over the rule's size, done because the measurement in progress depended on it). `vrad_noise_floor.ps1` reviews: deepseek-flash request-changes (two findings it ran: an uncaught error exited 0; relative folders), Haiku pass with nits over three rounds (cache keys, a stale CSV on failure), shop26 `lane_busy`; adjudicated after round three. 8cb184ae: glm-flash approve (22 synthetic cases), Haiku running.

## 2026-11-27, midday: where it stands
This section supersedes the "running" and "not started" lines above.
- **The Opus and Sonnet agents are out until 2026-12-03 15:00 ET** (weekly usage limit, hit about 02:50). The third wave stopped mid-work. Haiku agents (`scout`, `reviewer`) and the third-party lanes still run; so does the session model.
- **#174 and #171 closed** (31d6b2ba to 16da52b3; finished by the orchestrator on the owner's word, from the `impl` agent's three commits): the two uninitialised reads on the supersampling path were the whole of VRAD's run-to-run noise on both paths. Every CPU run and every GPU run of all nine comparison maps is now byte-identical. A luxel beside a lightmap position with no sample always qualifies for supersampling (what the stock build did by accident nearly every time; chosen by measurement: it keeps our CPU where it was against the stock reference, radiosity 0.012 and props 0.015, where "ignore empty neighbours" gave 0.057 and 0.076; it costs 5 to 11 % more supersample points). `-avx2` is accepted and ignored. CPU-vs-GPU limits in `vrad_tests.psd1` are 0.005 to 0.01 where the builds agree; known rows radiosity 0.06 and props 0.10 (#175: how the GPU supersamples luxels a face covers in part; with those luxels left alone the two paths agree to 0.0095 and 0.026), props_textureshadows 0.12 (#172). `run_compare_tests.ps1 -Tool vrad -All`: 9 of 9, twice, identical figures. Reviews: Haiku pass with nits, shop26 and glm-flash approve.
- **#161 closed** (see above); **#141 closed**.
- **fightspace3 does not finish in four hours** on master with #38, #140 and #141 (the run of 01:45 hit `timeout 14400`; its log stopped advancing two hours in, inside the visibility passes; which step was not confirmed: the direct sweep is about ten minutes now, so the mirror step is the likely one). Next: #140's per-eye window test before pairing, then #176.
- **Interrupted, saved as patches** in `game/bin/x64/tests/out/wip_2026-11-27/` (git-ignored, on E:; the session's scratchpad worktrees `wt/bw142` and `wt/bw149` hold the same but can be cleaned away): `issue142_uncommitted.patch` (the eye tile generator's scratch: `bw_eyes.cpp`, the cache suite, docs; about 420 lines, unverified, never built to completion as far as the record shows) and `issue149_uncommitted.patch` (the cubemap-only class: so far the fixture f33, the fixture tooling and `bspwalk_tier_diff.py`; unverified). Both apply to 1bb49067. The briefs (`brief_142.md`, `brief_149.md`), the scout notes they cite and the night's result files are in the same folder. Resume by giving an implementer the brief and the patch; nothing in either patch has been reviewed.
- The main checkout is current: every tool rebuilt at the pushed head (bspwalk 09:36, vrad after #174), the seven suites pass (`tests/out/logs/20261127_093618_suites`), `compare_vrad` 9 of 9 and `compare_vvis` pass.
- Open, 21 issues. Need the owner: #172 and #173 (each makes our CPU lighting differ from the stock reference on purpose), #77 (the slide launch height behind face 1160: 3D trace first), #97 (the candidate VMFs), #166 (the stair trace page), and one choice made without an answer that can be reversed in a few lines: known-difference limits instead of strict noise-floor thresholds. (The owner confirmed #174's "always qualifies" rule on 2026-11-27: quality over compile time; the CPU-GPU gap it leaves is to be closed on the GPU side, #175.) Waiting on agents: #142, #149 (patches above), #140 (next step), #176, #175, #144, #160, #115. Not started, need the GPU and a free box: #64 (the GMod check; closes #54), #158, #102, #98.
- Delegations since the list above: third wave launched 02:40 (#142 and #149 `impl-opus`, #174 with #171 `impl`), all three cut off by the usage limit within the hour; #174's measurement, rule choice, thresholds and review handling by the orchestrator (Fable), by the owner's instruction, because no implementer tier was available. Reviews of #174: `reviewer` (Haiku) pass with nits; review_fast shop26 approve, glm-flash approve.

## 2026-11-27, afternoon
This section supersedes the midday one where they disagree.
- **#142 closed** (560935f5, from the interrupted `impl-opus` commit plus the orchestrator's verification). An eye tile is made 16 lattice columns at a time and packed as it comes; the cluster rule gets one candidate per leaf a run of dropped heights crosses. Same samples: `-eyeverify` on all fixtures and on d1 at 8u, 4u, 2u; the 1,589 stored tiles of d1 at `-eyerefine 3` hash the same as before; tiers, sample count and ray count on d1 identical. Peak on d1: default 3,493 -> 2,792 MB, `-eyerefine 3` 7,700 -> 4,640 MB. New fixture `f34_hint_cluster_inside_eyes` (two hint boxes floating inside the eye volume): the only map where the cluster rule adds a sample. Three deliberate faults in the new code fail `-eyeverify` on it (only one failed before it existed); a fourth (appending the rule's additions instead of merging them) changes nothing stored and is noted in the code. The main checkout's bspwalk is rebuilt at this commit; its three suites pass (`tests/out/logs/20261127_144347_suites`).
- **#158 closed, default unchanged.** Constants 0.125 down to 0.015625 on d1 swap one 19,040-square-unit side for up to 33 small ones of the same total area: area-weighted error 11.251 -> 11.243, the solver's objective -0.006 %. The table is on the issue; the run files are in `tests/out/issue158/`.
- **#102: measured, waiting for the owner.** `.agents/scripts/hidden_face_savings.py` (87db4f12 to 3d4abc04, three review rounds). d1: 3.7 to 3.9 % of the faces hidden, 2.9 to 3.9 % of the file, at most 3 to 5 % of VRAD's samples; nine tenths of them are tier B (a search, not a proof). Recommendation on the issue: do not build the pass.
- **#175: the two "known difference" rows are the CPU's, not the GPU's.** Under the comparison maps' 45-degree sun the CPU tracer lets a sun ray through the seam between two sky triangles (traced: the ray from (1023, -313, 1) on `validation_radiosity` passes the sky ceiling at x = -2048 and hits a non-sky face 21,721 units on), which darkens the luxel columns at face edges by 12 and 24 %. With the sun at pitch -44, CPU against GPU is 0.0000 % on props and on radiosity. The stock compiler has the same leak. This is #173; the evidence and a recommendation (a watertight test on the CPU; the owner's call) are on #173. Taking a sub-position's cluster from the point in the face (item 3) changed nothing on either map and was not landed: alone it risks dark sub-samples where that point resolves to a solid leaf (item 2).
- **#175 item 9 fixed** (85e6d1b6): a GPU supersampling pass decided its samples again in every batch, from light the earlier batches had already rewritten, so a smaller buffer (less free memory) changed the lighting (270 and 584 faces of radiosity at 1M and 100k entries). The pass's samples are now decided once; every lump is byte-identical at both sizes on radiosity and props, and the default output equals the unfixed build's. New check: `.agents/scripts/vrad_ss_batch_check.py` (AGENTS.md). Reviews: `reviewer` (Haiku) pass with nits (it ran the check), review_fast glm-flash approve, shop26 `lane_busy`. #175 stays open for the items no map exercises yet (2 and 3 together, 4, 5, 6, 7, 8, 11, the bump basis on non-flat faces); the list is on the issue.
- **#175 item 11 fixed** (8c312d19): the GPU kernel handed a sample's four light-style slots to the first four styles of its cluster's list, before knowing whether a light reaches the sample, so in a cluster with more than four styles a light that does reach it was dropped. A slot is now taken where the light is added. New comparison test `many_styles` (`validation_vrad_manystyles`: six spotlights of six styles on two faces of a pillar, `-bounce 0`): with the old kernel one face had the styles (0, 33) against the CPU's (0, 34, 33, 32); now stock vrad, our CPU and the GPU are identical on it. Left and noted on #175: a face lit by more than four styles (the CPU's table is per face, the kernel's limit per sample), and two unmeasured differences on bump-mapped faces the reviewer read. The comparison harness's time limit for the GPU run now has a 30-second floor (it failed `full` on a busy box and could not pass a map the CPU lights in under a second). All ten comparison tests and the batching check pass; reviews: `reviewer` (Haiku) pass with nits, review_fast shop26 approve, glm-flash refused on quota.
- The main checkout is current at 8c312d19: bspwalk rebuilt 17:36 (the three walker suites and `lmoptimizer` pass, `tests/out/logs/20261127_173653_suites`), VRAD rebuilt about 18:10 (`run_compare_tests.ps1 -Tool vrad -All`: 10 of 10; the batching check passes). #77: the trace page for side 109196 on today's walker is `tests/out/trace_view/d1_side109196.html`, sent to the owner; both halves of the panel are kept visible only by eyes high in fall columns (about 224 units over the street, 143 over a prop top), and the question (can a player be there) is the owner's.
- #160: item 2 (the `ColumnSpan` clamp) dropped with the reason on the issue (the cluster marking's 1e-4 band and the unplaced-sample check of `-eyeverify` cover it); item 4 remains, to be done with #144's water-volume pieces.
- **#149 closed** (8c3855c3). bspwalk's `-out` JSON has the tier `cubemap_only` (a face no player eye sees but a kept `env_cubemap` does); `lmoptimizer.py --vis-only` / `--vis-debug` paint such sides `dev/reflectivity_90`, the scale report flags them, and the optimizer treats them as its low-priority group (uniform for the solver, like a never-visible side). The class only splits the visible set: `bspwalk_tier_diff.py --identity` (new) against the previous build holds on all 33 fixture maps and both d1 compiles. The face the issue named (side 113785, faces 16625 to 16630) is the check: the interrupted session's code claimed any face past the candidate cap as a player's untested, so that face stayed `visible`; the candidate sweep now pairs a block's player eyes before its cubemap eyes and such a face is swept for a player eye (traced: 67,693 and 256,267 candidates at the two finer levels, none found). d1 at the HL2 profile: 62 faces on 10 sides; the group lets the solver promote two more sides with none lost (+0.011 % of its objective; gmod profile: 7 sides, +0.036 %). New: fixture f33, `must_cubemap_only` in the harness and the verifier, the test hook `BSPWALK_SWEEP_BLOCK` (the cache suite runs the sweep fixtures with small sweep blocks). Where the class still takes a cubemap's face for a player's (a capped mirror, a cubemap in solid) is #177. Run files: `tests/out/issue149/` (`run_measure.sh`, `run_final.sh`). The main checkout's bspwalk is rebuilt at this commit; the three walker suites and `lmoptimizer` pass (`tests/out/logs/20261127_173653_suites`).
- Delegations this afternoon: #142's verification, fixture and landing by the orchestrator (the implementer tiers above GLM are out until 2026-12-03, and the work left was measurement and a 70-line fixture); reviews: `reviewer` (Haiku) pass with one comment nit, review_fast glm-flash approve (it rebuilt the strip and reference paths in its own harness), shop26 `lane_busy`. #102's script: `implement_single` (glm-5.3), accepted at the first attempt; reviews: deepseek-flash request-changes twice (one real finding each round: the compressed lighting lump's share, the face lump chosen without its lighting lump), `reviewer` (Haiku) fail once with a real defect (an `-hdr` compile refused; it made the compile to show it), fixed by the orchestrator, adjudicated after round three. #175: `scout` (Haiku) for the side-by-side of the two supersampling paths (accurate and useful; its "rare" guess for item 3 was right); the measurements, the trace and the batching fix (about 30 lines) by the orchestrator. #149: `scout` (Haiku) on the fan and face pass and on the worktree's state (it found the worktree's C++ work, which the orchestrator's own truncated `git status` had missed); `implement_single` (glm-5.3) for the Python tools: refused once by the Z.ai five-hour gate (`below_five_h`), relaunched after the reset at 14:58 ET, patch accepted at the first attempt (the run ended on a rate-limit error after its last check, with the patch complete; 100 optimizer tests pass). The walker's first form was the interrupted `impl-opus` session's; the rebase, the verification, the capped-face sweep (about 100 lines: over the orchestrator's size rule, done because no implementer tier above GLM was available and GLM's window was nearly spent), the low-priority group (15 lines), the docs and the measurements by the orchestrator. Reviews of #149: `reviewer` (Haiku) pass on the first form; then fail on the sweep change with a real cursor fault (unreachable in practice: it needs 262,144 cubemap eyes in one block; fixed); review_fast glm-flash approve (walker), deepseek-flash comment with three small findings (tools), shop26 approve with the same cursor finding (the sweep and the group); glm-flash stopped on its five-hour limit in the last round (Z.ai reset about 20:00 ET).

## 2026-11-27, evening
- **#178 filed and closed; the cause is the build, not the rule** (841747fe, corrected by 087abc17). On a room built on the grid our build added 1 % less light in the first bounce than the stock compiler (0.134 % of the lightmaps), the direct lightmaps identical. `AddSampleToPatch` takes a sample into every patch its square reaches, and a luxel beside a patch only touches it: the test falls on the last float bit, a whole luxel row at a time. VRAD is built `/fp:fast /arch:AVX2`; in `polylib.cpp` (the sample centres, the patch windings) the compiler fuses multiply-adds and the points come out a float step from stock's. With `float_control(precise, on)` and `fp_contract(off)` in that file (under `#ifdef VRAD`: VBSP and VVIS untouched) every patch gets the stock compiler's direct light: 1,120 of 1,120 and 892 of 892 patches on the two rooms measured (844 and 656 before). The first fix (a 1/32-unit margin so that touching always counts, 841747fe, pushed) was a workaround and is removed: stock's ties are not "touching counts", and on a sunlit room the margin was as far from stock as the old build. Stock against our CPU now: 0.0041 % on the new comparison test `bounce_shadow` (0.134 originally), 0.0261 % on `bump_sky`. What is left is in the transfers between patches (the first bounce still differs 0.03 to 0.4 % with identical patch light). How it was found: `-dump` on both compilers writes each leaf patch's light (`bounce0_0.txt`; they went into the game directory then, so the files had to be moved between runs, and since #190 they go to `<map>_dump` next to the BSP), compared per patch (`patchdump_diff.py`, session scratchpad).
- **#173: an experiment, not landed.** The same pragmas in the CPU tracer (`raytrace.cpp`, `trace2.cpp`, `trace3.cpp`) and VRAD's `trace.cpp` and `vismat.cpp` change nothing on the three rooms. The patch is `tests/out/issue175/strict_fp/experiment_all.patch`; noted on the issue.
- **#175: the GPU's sky ambient on bump faces fixed** (5816b5da). The kernel counted a sky direction for a normal when its dot was over 1e-6, the CPU when over `EQUAL_EPSILON` (0.001): one bump lightmap came out 1.8 % darker on every wall of one orientation of a sunlit bump-mapped room. With 0.001 in the kernel, CPU against `-cuda` is 0.0002 % there (0.0167 before). New comparison test `bump_sky`. This is item 13 measured; item 14 (a soft sun) shows nothing; the two bump-face items show nothing under a point light either. The list of what is still open is on the issue.
- **#179 filed and fixed** (c5bb1bc1, deb88d59, b23a26de, 6ef21b78): `compare_harness.ps1` stopped every `vbsp`, `vvis`, `vrad`, `vvis_optix` and `vrad_rtx` on the machine at each test start (it cut off a `vrad_noise_floor.ps1` run of this session, and would end a compile started from Hammer). It now stops only a tool whose command line names the test's own working path. Comparison runs can now run beside other VRAD work.
- **Where the tracker stands, 2026-11-28 04:40 ET: 17 open.** Closed this night: #177, #184, #185, #186, #115, #175. Waiting on the owner (each has measurements and a recommendation on the issue): #77, #97 (and #99 behind it), #102, #166, #172, #173, #180 (and #183 behind it), #182; #98 wants a design decision and #150 is parked by the owner. Waiting for an implementer above GLM (`impl` and `impl-opus` are refused until 2026-12-03 15:00 ET; all four need iteration against a live build or the GPU): #139 (now unblocked: #115 and #164 are closed), #140, #144 together with #160 item 4, #176. Nothing else is open.
- **#115 closed** (30ce2baf, e3c0a105). Item 2 measured with six new counters (`seam_no_region`, `seam_no_fit`, `seam_no_fit_gap`, `seam_no_inset`, `seam_few_planes`, `seam_no_convex`; with the fillers they add up to `seam_contacts`): on d1_trainstation_02, d1_trainstation_03 and d2_coast_11 not one contact is lost to the gap tolerance the review suspected, and nearly all contacts without a filler are pairs of sides that share a plane without overlapping. No tolerance changed. Items 5 and 7 need no change on today's code (by design; already handled by `ArcStandEye`), item 3 has no map that shows it.
- **#175 closed.** Everything measured is fixed; the two leftovers no map shows (a face lit by more than four styles; the any-hit program and `allowBackface`) are in `docs/known_issues/vrad_rtx_active_bugs.md`, section 2, with the list of CPU rules the kernel mirrors on purpose. Read that section before changing either side of the gather.
- **#185 filed and fixed: the DLL's incremental lighting walked freed lights** (216c278d, f12165b6). The per-cluster light lists (this fork's) kept pointers to lights that `CreateDirectLights` and then `CIncremental::PrepareForLighting` free. They are freed with the lights now and rebuilt in `RadWorld_Go` after the incremental pass has dropped its lights; the walk over every light keeps the per-lane PVS test when no list filtered. Found by reading (two Haiku reviews); the entry point needs a host that drives the DLL, so there is no test. The command-line path is byte-identical.
- **#186 filed and fixed: a `-cuda` leg that fell back to the CPU passed the GPU comparison** (3385c41f and the commit after it). Seen once: the `quick` test out of VRAM at start-up (something else on the box held it), CPU against "GPU" 0.0000 %, PASS. The harness now fails the test when the `-cuda` leg's log says `falling back to CPU` for any step (OptiX start-up, the bounces, the supersampling buffer). Checked with the GPU hidden (`CUDA_VISIBLE_DEVICES=-1`): fails; normal run: passes. With #184 that is two ways the suite could pass without checking what it claims; both closed the same night.
- **#175 item 8**: under `-noextra` the GPU path no longer allocates its 4.8 GB supersampling buffer (0f5b7776; lightmaps byte-identical). Item 13 is void: the CPU zeroes a sample's bump results for a light whose flat result is zero (`GatherSampleLightSSE`), so no light reaches only a bump direction on either path. Left on #175: item 7 (measured harmless) and a face lit by more than four styles.
- **#175 items 2 and 3, and the CPU's light lists** (5e7b5120, e95cd8ef, 2d604b09). Item 3: a supersampling sub-position took its cluster from the point one unit off the face; it now reads the lane's cluster that the CPU code has just computed from the point on the face (one BSP descent less per sub-position). Item 2: the kernel gave a sample in no cluster (-1) no light; it now walks every light, as the stock rule does (`PVSCheck` answers visible for -1), and the upload says how many such samples a map has. No comparison map has one, so the path was exercised by force (every sample's cluster set to -1 through a temporary switch: lightmaps byte-identical to the normal run on five maps). The three reviews of that then found that **the CPU's per-cluster light lists, this fork's shortcut, differed from the stock rule in two corners**: a pack in a real cluster whose list is empty walked every light with the PVS test off, and a no-cluster sample beside samples in real clusters got only the union of their lists. Both follow the stock rule now, which is also what makes a GPU sample independent of its pack-mates' clusters. Every CPU and GPU output byte-identical on the fifteen maps throughout.
- **#177 item 2: a face only a cubemap inside solid sees is `cubemap_only`** (6669f2a3, 9b202a11). Measured first: with `-keepcubemaps` d1 has three cubemaps in solid and 37 faces were a player's only because one of them sees the face. The solid block of the face pass asks the player's viewpoints first, then the cubemaps (`SolidSeesFace` takes the lot; the two lots of a path share one pair budget, from the Haiku review). d1 with `-keepcubemaps`: hidden faces identical, `cubemap_only` 63 to 91 (28 of the 37; the other 9 are found by a player eye at a finer level, which the early verdict used to cut off); default run identical face for face. Fixture f36 (f23's map with an `env_cubemap` in the wall): fails on the walker before the change (0 of 10 sides), passes after. Item 1 (capped mirrors) is left as it is on the measurement: 0 faces on four real-map runs, 714 capped-mirror sweeps on the coast map included.
- **#184 filed and fixed: the VRAD comparison tests could not fail on a lightmap difference under `-SkipVisualCheck`.** Over its limit a difference only printed a warning (the screenshot comparison was the judge, and it was skipped), so every `N/N PASSED` of this campaign checked crashes, timeouts and structural differences only. The figures behind the limits were measured apart (`vrad_noise_floor.ps1`), and in the last full run the one over-limit line was the new barrel test's reference leg, so nothing is known to have slipped through. `compare_harness.ps1` now fails the test in both modes (the screenshots are still compared first when not skipped, for the record). Checked with a mutant: the barrel test with its old reference limit fails, exit 1.
- **#183 filed, blocked by #180: on slanted faces our patch light differs from the stock compiler's.** Barrel map: stock against our CPU 0.0233 % of the decoded light, 2.9 % on the slab's underside (bounced light only); two stock runs differ by 0.0001 %. Direct light identical; the per-patch direct light (`-dump`) differs on 53 of 128 facet patches and on no flat one. A sample's centre on a facet is a whole number or one float step above it, and the neighbouring patch takes or drops the sample on that bit (`AddSampleToPatch`'s all-or-nothing bounds test: #178's tie, where the arithmetic is not exact). Strict arithmetic for all of `lightmap.cpp`, and `fp_contract(off)` alone, change nothing (both built and measured, then removed). No float mode gives stock's bits; a weighted rule (#180) ends it. `barrel_bump`'s reference limit is 0.03 for it.
- **#177: the measurement is in, and it says leave item 1 alone** (b726bd20, 92110017, 67b09062, pushed). Six counters on the console and in the `-out` JSON (`claimed_mirror_sweep`, `claimed_mirror_picks`, `claimed_solid_view`, each with a `_cube` figure) count the faces the three rules of the issue give a player without naming the eye. On d1_trainstation_02 (vis'd, 19 cubemap-only faces, no reflective face), d1_trainstation_03 (17 cubemap-only, no reflective face) and d2_coast_11 (462 reflective faces, 714 sweeps through a capped mirror; the two stock BSPs carry no vis data): 0 faces by every path. Only the two mirror fixtures at `-eyespacing 2` reach one: f17 17 faces and f27 1 by a capped mirror's picks, none with a cubemap eye on the mirror. No map here has a viewpoint in solid. Tiers identical to the build before on d1, f17 and f27; the three walker suites pass.
- **#180 filed, the owner's call:** the stock rule for a patch's first-bounce light (the mean of its lit samples plus a ring of neighbours) puts 2 to 3 % too much light into the first bounce beside hard shadows on two of three maps; the mean over the patch is right and free but moves our lightmaps 0.5 % from stock. Recommendation on the issue; to be decided with #172 and #173.
- **#115 item 8: tried, not landed, and why is on the issue.** A fixture cannot show the plain jump's standing curve: wherever a plain arc flies, the air under it already has node eyes or a fall column to the same height, so a walker without the curve passes the same map (checked with a mutant build: the witness of the test face is a fall-column eye). Under a low ceiling the curve's only own eyes are 3.3u above where a standing hull fits. The map does keep a plain jump as the kept arc (a 90u ceiling blocks every duck-jump), so the fixture built from it is **f35 `f35_plain_jump_low_ceiling`: a platform reached only by a plain jump** (024b1c76): it passes on the current walker and fails ("missed must_reach") on a walker with the plain arc removed from `ComboArcs`; no fixture kept a plain jump as a pair's free arc before. The first attempt (brief, scout notes, GLM's patch, a V-pit variant) is in `tests/out/issue115/`.
- **#175 item 5: the GPU ignored the 3D skybox** (3e4f9b53, notes 5551bd11). The CPU traces a sun or sky ray that reaches the sky again inside the 3D skybox (`TestLine_DoesHitSky`), so skybox geometry shadows the map; the kernel did not. On a room with one block in its skybox: CPU (= stock) against `-cuda` 79 % of the decoded light. The kernel now makes the same second trace (`TraceSkyRayIntoSkybox`; the sky cameras are uploaded beside the sky directions; a sample in a sky camera's own area carries a no-recurse bit in `lightFilter`). 0.0000 % on the room, also with `-noskyboxrecurse`. New comparison test `skybox3d`. Note the option's name: `-noskyboxrecurse` (a wrong spelling only prints the usage and lights nothing).
- **#181 filed and closed: a dropped form factor** (d6276f5a). `FormFactorPolyToDiff` returned 0 for a whole polygon when the length of a cross product of two unit vectors, used as a sine, came out as 1.00000012 (a right angle in floats); `MakeTransfer` then dropped the pair. A patch at a corner lost its neighbour across the corner, a fifth of what it gathers. This is what still separated our first bounce from stock's with identical patch light: on the embedded-box room it happened five times, four of them the patches where we were 9 % darker than stock and the fifth a patch stock drops as well. The sine is clamped. Found by dumping one patch's transfer list beside its healthy neighbour's (the experiment switches `VRAD_DUMP_TRANSFERS` and `VRAD_FF_CLAMP` are in `tests/out/issue175/strict_fp/experiment_all_v2.patch`, which applies to bff4e195; not landed).
- **#175: bump lighting on displacements and smoothed faces was wrong on the GPU** (c0209cf0). The CPU builds a face's three bump directions per sample, from the sample's own normal, when the face is a displacement or not flat; the kernel used one set per face. On a bump-mapped displacement hill: the flat lightmap identical, the bump lightmaps 42, 5 and 4 % off, 5.3 % of the decoded light under sky and 1.1 % under a point light. Two changes: the kernel builds the directions per sample (`GetBumpNormalsPerSample`; `GPUFaceInfo` gains `perSampleBump`, `bumpLeftHanded` and the S vector), and the sky ambient applies the CPU's group rule (the CPU gathers four samples at a time; a direction that one of the four faces still lights the bump directions of the others, uncounted). 0.0005 % and 0.0012 % now. New comparison test `disp_bump`. The first form of the group rule let a sample whose own sky directions are all blocked get bump light through a mate; both reviewers caught it (the CPU zeroes a sample's bump results when its flat result is zero) and b930de3c gates on the sample's own flat sum (checked on the hill under a half roof: 0.0023 %). Supersampling sub-positions are gathered in fours on the CPU too and keep the per-sample rule here (their groups are not uploaded): a smoothed bump-mapped brush face under sky can still differ a little in its supersampled luxels; no map has one (displacements are not supersampled).
- **#175, after the bump fix: pushed (c0209cf0, b930de3c, 5d7a7574), and the supersampled case is measured.** Reviews ran three rounds (round two: shop26 approve, DeepSeek low notes only; round three, Haiku on 5d7a7574: pass). One reviewer wanted a regression test of the flat gate on the half-roofed hill: the kernel from before the gate, compiled to a scratch PTX (`tests/out/issue175/disphill/roof_amb/gpu_pregate`), gives a byte-identical lightmap there, so that map does not reach the case and no test was written. The item both outside reviewers raised is real: **VRAD smooths any two brush faces under 45 degrees apart that share an edge** (`smoothing_threshold`, no smoothing group needed), so a curved wall or arch with a bump-mapped material is a "not flat" bump face, and unlike a displacement it is supersampled. On a barrel vault of eight facets (`tests/out/issue175/make_barrel.py`, `run_gen.sh`): CPU against `-cuda` 0.0169 % of the decoded light under sun and sky, 0.0319 % under the sky ambient alone, the facets' bump lightmaps 0.03 to 0.47 % darker on the GPU, the sun alone and `-noextra` exact. Cause: the CPU gathers a supersampled luxel's four ambient sub-positions as one group of four (the same group rule as for primary samples, a sub-position outside the face included); the kernel lit each alone. **Fixed in bf6be560** (local until its reviews are in): the collector uploads the four as a flagged group on a face that is not flat and has bump directions, the kernel reads the three mates from the launch buffer. Barrel: 0.0001 % (sun and sky) and 0.0003 % (sky ambient alone). New comparison test `barrel_bump`.
- The clamp's effect on every comparison map is in `tests/out/issue175/clamp_table/noise_floor.csv` and on #181: `bump_sky` 0.0261 -> 0.0002 %, `bounce_shadow` 0.0041 -> 0.0015 % (their reference limits are 0.005 now), radiosity 0.0075 -> 0.0113 and quick 0.0063 -> 0.0078 (inside their limits; taken to be pairs the stock compiler drops and we keep, not traced there).
- **#182 filed, the owner's call:** the same function takes its angle with an arcsine, which is wrong above 90 degrees (a small patch beside a large near one). With the true angle (`atan2`) the first bounce gains 0.3 to 2.3 % on five maps and the lightmaps move by up to 3.5 % (the room with detail boxes). Found by the three reviewers of #181's fix, each against the exact integral. Recommendation on the issue: fix it, decided with #180 and #173.
- A false lead, for the record: on the embedded-box room (`make_embedded.py`) the GPU differed from the CPU by 0.17 % with direct light only. It was the map's coincidence (the light stood where rays from the samples above a box meet the box's top exactly on an edge): with the light off the grid (`make_embedded_offgrid.py`) CPU against GPU is 0.0001 % and stock against CPU 0.0000 %. Edge ties are #173. When a generated test map shows a CPU-GPU difference on a few luxels, move the light off the grid before reading anything into it.
- The main checkout's VRAD is rebuilt at these commits; all thirteen comparison tests pass (`tests/out/issue175/compare_all_skybox.log`, and `compare_all_clamp.log` with the clamp). The reference-against-CPU table of the strict build is `tests/out/issue175/strict_table/noise_floor.csv`.
- Delegations this evening: #178's diagnosis, both fixes and the test entries, #175's kernel constant (3 lines) and #179's cleanup block (15 lines) by the orchestrator: measurements, and changes under the size rule, with no implementer tier above GLM available and GLM's window spent until 20:00 ET. Reviews: #178's margin: `reviewer` (Haiku) pass with nits twice, review_fast shop26 approve. #179: `reviewer` (Haiku) pass with nits (a stricter end-of-name match, a clear error when another run holds vvis_optix.exe, a warning when a leftover cannot be stopped: all applied). The strict-arithmetic and sky-threshold commits: `reviewer` (Haiku) pass with nits (comment accuracy; applied); review_fast got no verdict twice (shop26 `lane_busy` with this session's own #179 review, glm-flash refused by the five-hour gate, deepseek-flash at its daily cap), then at 20:03 ET shop26 approve and glm-flash approve, low notes only (the strictness holds where the header helpers are inlined, which is the release build that was measured; the kernel's threshold is a hand copy of `EQUAL_EPSILON`; on the CPU a direction behind a sample's flat normal still lights its bump directions when a pack-mate has it in front: on #175). `scout` (Haiku) for #115 item 8 (the fixture that keeps a plain jump as a free arc): accurate, file and line for every claim, inferences marked. #115 item 8's fixture: `implement_single` (glm-5.3), 13 minutes, the patch applied cleanly, its verifier passes and the map compiles and passes on the host at the first attempt; not landed because the brief's premise was the orchestrator's mistake (it said only arcs fly over a pit; fall columns do too), found by the host's mutation check. The rework into the reach fixture: `implement_single` (glm-5.3) again, 5 minutes, accepted at the first attempt (the premise checked with a mutant before the brief this time). Its reviews: `reviewer` (Haiku) pass with three wording nits (applied, 077def12); review_fast deepseek-flash comment with three low notes (a comment with the ceiling relation backwards, where the "only" comes from, the standing reach as an open-air bound: applied, e03fc5bb), shop26 timed out at its 20-minute limit after confirming the generator's output and the first-free rule; the fixture suite (35) and the eye cache suite (42 checks) pass with it in (`tests/out/logs/20261127_203516_suites`). The harness's last notes after its third review round (shop26's two, Haiku's one) were applied and adjudicated by the orchestrator. #175 item 5 (the 3D skybox recursion, eight files, about 150 lines): `implement_single` (glm-5.3, `no_build`), 9 minutes; it compiled on the host and passed the acceptance check at the first attempt. Reviews: deepseek-flash approve and `reviewer` (Haiku) pass with nits (a per-sample leaf lookup with no sky camera, a message on every batch, comment accuracy: applied by the orchestrator); shop26 `lane_busy` (another session). #181's diagnosis and its three-line fix by the orchestrator; reviews: shop26 approve, glm-flash approve, `reviewer` (Haiku) pass with nits (the comment overstated how often the sine exceeds 1; it replicated the normaliser to measure it), and all three found #182 on their own. #175's per-sample bump basis (three files, about 110 lines): `implement_single` (glm-5.3, `no_build`), 7 minutes, compiled and correct at the first attempt (the point-light case exact); the sky ambient's group rule (about 40 kernel lines, a follow-up found by measuring the first patch) by the orchestrator.
- Delegations, night of 2026-11-27 to 28: #177's counters `implement_single` (glm-5.3, `no_build`), compiled and right at the first attempt; reviews Haiku pass, shop26 approve, DeepSeek comment (one shared finding, fixed by the orchestrator; Haiku round two corrected a comment). #175's supersampling groups: `scout` (Haiku) for the facts, accurate where checked; `implement_single` (glm-5.3, `no_build`), compiled and measured right at the first attempt (it also wrote itself a g++ model of the rule in the container); reviews Haiku pass with one comment nit, shop26 and DeepSeek pending when this was written. The bump fix's round three (Haiku on 5d7a7574): pass. #183's diagnosis and #184's harness fix (14 lines) by the orchestrator: measurements and a change under the size rule.
- Delegations, 2026-11-28 early: #175 items 2 and 3 and the CPU light-list rule by the orchestrator (6, 35 and 30 lines: under the size rule, each from a review finding on a change in hand); reviews Haiku pass with nits on each, shop26 comment and glm-flash request-changes on e95cd8ef (the same two points as Haiku, both answered by 2d604b09). #177 item 2: `scout` (Haiku) for the facts, accurate where checked and it named the closest existing model (the mirror loop); `implement_single` (glm-5.3, `no_build`) wrote the change and the fixture, compiled and passed at the first attempt (it built itself a g++ harness around the edited function and ran the Python fixture verifier in the container); Haiku failed it on one narrow case (the pair budget split over the two lots), fixed by the orchestrator (9b202a11).
- Delegations, 2026-11-28 03:00 to 04:40: #185's fix and its correction, #175 item 8 and both harness guards by the orchestrator (each under 30 lines, each from a review finding or a failing run in hand); Haiku failed 216c278d (a second free in the same call) and passed the correction; shop26 and glm-flash approved 216c278d without seeing that (the file that frees was not in their extract: put `incremental.cpp` in the extract next time a light's lifetime is under review). #115 item 2: `scout` (Haiku) for the three remaining items, accurate and it showed two of them moot; `implement_single` (glm-5.3, `no_build`) for the counters, compiled and right at the first attempt; reviews Haiku pass, shop26 and DeepSeek approve.

## 2026-11-28, evening (new session, continuing the campaign)
- Owner decisions: #172, #173, #180 (with #183), #182: fix all four, correct light over stock; reference limits become known-difference limits. #102: build in full as an opt-in and measure more maps before judging it. #77: the trace page is the proof; the witness is egregious (fix). #98: owner asked what "occluder" means (answered: vvis/PVS occlusion); still parked. #166 and #97: the owner will look one at a time, #77 first.
- #77 cause from the trace log: face 1159's ray enters facade brush 74 exactly on its edge at z 128 (74 sits on 73, whose top covers 74's nodraw bottom); `DirSegmentBlocks`' tie rule ("a tied nodraw side is an edge: the safe side") lets it through. Second fault: the witness's eye column reaches 188u over a prop top.
- Delegations: #77 `impl-opus` (starts above GLM: iterates against live d1 traces and a fail-first fixture; brief `brief_77.md` in this session's scratchpad); VRAD fixes `impl` (starts above GLM: every step is a measurement against the comparison maps and the GPU; `brief_vrad_fidelity.md`); #102 `--drop-hidden` `implement_single` (glm-5.3, on an extract).
- #98 built on the owner's word (2026-11-28): `impl-opus` (starts above GLM: a new subsystem in the vvis flow, checked against compiled fixtures, a ray-sampling soundness script and real maps; `brief_98.md`).
- Running: fightspace3 bspwalk end to end on master's main-checkout build (6 h limit; scratchpad `fs1/`), to find which stage keeps it from finishing (#140, #176).

## 2026-11-29, early morning
- Merged and pushed:
  - #77 (0ffd1ffa): two review rounds. Round-2 Haiku pass plus shop26 and glm-flash approve. The orchestrator did two review lows inline (tie overflow branch, comment). d1_02 tiers identical; suites pass. The trace in master shows witness rays 46u and 8u deep through solid brushes for faces 1159 and 14705, now hidden.
  - VRAD #172, #173, #180, #182, #183 (373468d5).
    - The Haiku reviewer found a real bug: the ray-stream flush skipped the shear guard (0/0 gave a false hit in the default CPU vis matrix). The orchestrator fixed it inline (9903a7e8); review_fast (shop26 and glm-flash) approves.
    - The first master comparison failed because a vrad-only build linked a day-old raytrace.lib. `worktree_build_setup.sh` now builds src/raytrace first and relinks VRAD when the library is newer (0ef18ce4, 4f442c65). After that the suite passed 15/15.
  - #98 (6d3d3159, opt-in): three review rounds.
    - Round 3: the `impl-opus` agent did the eight fast-review findings.
    - The orchestrator adjudicated the rest without another round: BOM handling as in vvis, BSP read errors exit 2, docs say which fixtures pin what.
    - Sight-line 27/27; owner note on #98; follow-ups in #192.
- Filed: #191 (vrad -fast displacement samples have no area), #192 (#98 follow-ups).
- Delegation: fightspace3 stall, `impl-opus` (starts above GLM: it is profiling and fixing against hours-long live GPU runs; brief `brief_fs3_stall.md`, branch claude/fs3-stall).
- Review lanes: shop26 timed out on two of five groups (VRAD series, #98 round 3); GLM-flash carried those.

## 2026-11-29, morning
- Merged and pushed:
  - #191 (95387d7e): `-fast` displacement samples on the full path's grid with per-cell areas. GLM's first patch changed nothing (bounce sums scale with patch count); `impl` found the missing area and the wrong grid. Brush faces under `-fast` are left to #193.
  - #189 (42202084, 8362b9d5, doc fix 4dfb4c42): settled with no compiler change. `-mergeflow` drops 457-635 on d1_02, and `vvis_chain_line.py` proves no line passes the default flow's 17-portal chain (113,864 LPs, exit 1, both directions). Three review rounds on the tool; the orchestrator adjudicated the leftovers (non-finite LP results count as failures, `--slope` < 1 refused, grazing-line and fan-budget wording).
  - fightspace3 face pass (8514cfad, Refs #140; filed under #176 too, but it touched neither of its items): phase timing lines and four exact speedups of the capped-mirror sweep. The final review's lows were fixed inline (a coordinate bound on the linear mirror test, the unlocked count read documented, `BSPWALK_FACE_ONLY` gated on `BSPWALK_DEBUG`). d1 tiers are identical to master at the default spacing and at es4; suites pass on master.
  - fightspace3 still does not finish level 0. The mirror loop is the remaining cost: one face pairs every candidate through each of ~900 coplanar water windows separately. Next: a merged window per coplanar water surface (geometrically the same union, but the hashed pairs change, so prove any tier move with traces), and #176 item 1 (per-piece sureness).
- Owner decision: #190 item 1, keep the CPU tie rule; quick's 0.006 % is a known tie difference.
- Delegations:
  - #189 round 3: `impl` (Sonnet), the same agent as rounds 1-2; accepted.
  - #189 reviews: Haiku FAIL on round 2 (all fixed by round 3, plus a wrong doc figure the orchestrator fixed). review_fast: shop26 busy, deepseek-flash stood in; it and glm-flash both found the slope and LP-status points, already fixed by round 3.
  - fightspace3 review fixes: the orchestrator (under 30 lines, from review findings). A Python byte replace on a CRLF file turned a `\n` escape into a real line break; check the build's exit before trusting suite runs on a "fresh" exe.
  - #193 and #190 items 2-4: `impl` each (starts above GLM: both are measurement loops against live VRAD compiles).
  - #187 + #188: `impl` (starts above GLM: traces and tier diffs on d1 against live bspwalk runs).

## 2026-11-29, afternoon
- Merged and pushed:
  - #193 (59f09804): `-fast` brush faces take the full path's samples, luxels and radial (`UseFastLuxelGrid` keeps the fast grid for displacements and the incremental DLL). `-fast` vs full: dispbump 5.67 to 2.92 %, quick 1.72 to 0.87, radiosity 4.53 to 3.42, d1 16.78 to 12.28. The rest is the quarter sky rays and whole-face patches, left alone. Also fixed: `-fast -cuda` left brush faces black on master (zero normals); `-dlightmap` crashed on any face no styled light reached (slot 1 marked but never allocated; it now holds a copy of style 0); `-fast -dump` on a displacement crashed (`WriteWinding` NULL).
  - #187/#188 (96e8ddf9): no behaviour change. #187 was already fixed by #77 round 1; now pinned by a selftest on d1's sheet. #188's three items were measured on d1 and none justified a change (largest: one face of 28,216). Follow-up #195: 9 eye clusters with no sample keep 3,889 d1 faces visible untested.
  - #190 (243407cd): bounce visibility honours `-textureshadows` alpha on both CPU and GPU (correct light over stock; the first attempt went the stock way and was sent back). The CPU no longer counts a transparent triangle past the ray's end, and OptiX any-hit sees each triangle once (only with `-textureshadows`). New comparison test `local_textureshadows` (the map BSP must be compiled into `tests/maps`). Full VRAD suite on master: 16/16.
- Owner decision: #190 item 1, keep the tie rule (noted on the issue).
- Delegations:
  - #193: `impl` (Sonnet), accepted. Reviews: glm-flash and deepseek-flash approve; Haiku PASS WITH NITS. Round 2: shop26 and glm-flash both found the `-dlightmap` NULL slot; Haiku found the `-dump` guard sat after an earlier crash. The orchestrator fixed both (under 30 lines) and adjudicated at round 3.
  - #190: `impl` (Sonnet). Item 2 was reworked on the orchestrator's instruction. Reviews: glm-flash approve with one low and notes; shop26 timed out; Haiku FAIL on two points that were wrong (it did not know the owner's decision in this session). The orchestrator applied four small fixes.
  - #187/#188: `impl` (Sonnet), accepted. Haiku PASS WITH NITS (doc wording); deepseek-flash low (the selftest could pass vacuously), fixed.
  - #140 tile-major mirror loop: `impl-opus` (starts above GLM and Sonnet: the same eye-store and concurrency code the fightspace3 agent profiled, with hours-long live runs).
  - #192: `impl` (Sonnet), accepted. Round 1, 11 items, fixed by the implementer (cell tolerance scaling found by three reviewers). Round 2: shop26 and glm-flash approve, Haiku PASS WITH NITS. Round 3 adjudicated by the orchestrator: fractional `$nocull` made a face two-sided (vvis and checker now need the whole part nonzero) and a doc overclaim, both fixed; ungrown boxes (only keep pairs) and the suite's text checks left. GLM-5.3 finding "stats script missing" rejected (the extract left it out).

## 2026-11-29, evening
- Merged and pushed: #192 (d930d3e8), `vvis_optix -occluders` soundness. Checker: 0 wrongly removed pairs on d1_02, d1_03, coast, fightspace3; default flow byte-identical; vvis suites pass on master. Item 2 (make it the default) is the owner's.
- Merged and pushed: #140 (2673ca4b): count pass before the mirror loop and kept tile boxes. d1 tiers and face rays identical at both spacings, suites pass on master. The level 1 regeneration cut on fightspace3 is unmeasured: the run was stopped at about 11,700 s on a box shared with the #195 runs. Needs a quiet-box rerun (more than 3 h); #140 stays open for it.
- Filed #196 (confirmation hash, blocks #195). Next: #196, then #195 (rebase on master, reword its Sonnet trailer, add interior part samples for its 7 faces), then #139, #176 item 1.
- Delegations:
  - #195: `impl` (Sonnet; starts above GLM because the cause had to be found by live d1 runs). Branch `claude/issue-195` (479a4d49, 63670e41; trailer says Sonnet, reword before merging), not merged: every bare cluster now gets its parts' vertices as samples (d1: 0 bare clusters, untested faces 3,889 -> 32, tier B 1,023 -> 2,029, face rays x23), but 16 of the 1,006 newly hidden faces are seen by a clear ray in another run. Held behind #196 (filed: `ConfirmPairs` picks each eye's 24 face samples by a hash of its rank, so a face seen through one eye and one point is found by luck); 7 more need denser samples inside the parts (stays on #195). Write-up: that session's `result_195.md` (scratchpad, not durable; the essentials are on #195 and #196).
  - #140: `impl-opus`, accepted (reason above). Reviews: shop26 and glm-flash approve; Haiku PASS WITH NITS. Haiku and glm-flash both found that the never-freed kept boxes counted against the budget could make every tile make evict every idle tile at a small `-eyecache`; the orchestrator fixed it (tiles get the budget less the boxes, at least a quarter).

## Seen in passing
- VRAD, 2026-11-27 (from the Haiku reviewer's reads; the first checked by grep): `PrintAndResetParallelFaceVectorWarnings` (`lightmap.cpp`) has no caller, so the warning about faces with parallel texture vectors that `CalcFaceVectors` counts is never printed; two lines after a `break` in the kernel's point-light loop are dead; on the CPU a point or spot light's shadow fraction multiplies only the flat dot, not the bump dots (`GatherSampleStandardLightSSE`), which differs from the kernel only where visibility is fractional (texture shadows): #175's item 14, still unmeasured.
- VRAD's DLL path (incremental lighting), from the reviews of #185, none reachable today: `FindAmbientSkyLight` (`vraddetailprops.cpp`) caches a light pointer in a function static that nothing invalidates; the GPU light table is uploaded once in `RadWorld_Start`, so an incremental `-cuda` run would read a stale table (the DLL never sets the GPU flag); `FreeDLights` and the incremental pass free a light without its `pvs` array (a small leak per relight).
- VRAD GPU host, from a review (2026-11-28): `direct_lighting_gpu.cpp` sets the light count before it checks the device allocation of the light array, so after a failed allocation the kernel would index a null array. Unlikely (the array is small), unhandled.
- The vvis comparison test copies `vvis_optix.exe` and its DLL into the SDK install's `bin/x64` (`Install-VvisBinaries`) on every run: a test harness writing into a Steam install. It could run from a scratch copy of the folder instead.
- `test_compile_rad_enforces_timeout_and_exit_code` failed on the loaded box (a wall-clock limit): filed as #168 and fixed.
- vvis (#170): whenever any branch is queued anywhere, a spinning waiter walks the portal order from the first unfinished portal to the one it waits on. Not measured as a problem; a bitmap of non-empty queues would bound it on a map with tens of thousands of portals.
- VRAD, from the #161 scout's read (none verified by a run): `-avx2` only changes the banner; `-final` and `-extrasky` raise the CPU's sky sample count but the GPU's stays at 162 directions; GPU supersampling falls back to the CPU path with only a Warning when its buffer cannot be allocated. (The scout's fourth point, that `image_compare.py` compares only the flat lightmap, is wrong: it compares all four blocks of a bump face, checked 2026-11-27.)
- VBSP areaportals, from the scout's read (not verified): a water-fixed areaportal brush may not be removed from its leaf (`brushbsp.cpp:806` tests for exactly `CONTENTS_AREAPORTAL`, `csg.cpp:377` ORs water in); the `PortalVersion` key is not read by the compiler.

# Handoff, 2026-11-15 (lmoptimizer --vis-only; vis_simulator retired)

## Done
- GUI: Debug VMF checkbox on the Optimizer tab (ba91f3b1); `--vis-debug` paints func_detail sides (e0cb14ac). `lmoptimizer.py --vis-only` (compile + bspwalk + paint, no VRAD or solver) replaces `vis_simulator.py` and its GUI, both deleted; the bspwalk block, side matching and texlight sides are one copy shared by both paths. On f26_seam_wall vis-only, the optimizer's `--vis-debug` and the old simulator paint the same 88 sides hidden.

## Not done
- A map whose own scales exceed VBSP's limits fails under `--vis-only` (no baseline scale search); `--bsp` works around it.

## Delegation log
- GUI toggle and func_detail paint: orchestrator (under 30 lines each); review_fast shop26 + deepseek-flash (GLM weekly quota at 96%).
- `--vis-only` + simulator retirement: `impl` (Sonnet), started there because GLM's weekly quota refused (`implement_single` shares it); passed first try. Orchestrator added the GUI output-name guard. Review: review_fast shop26 (GLM skipped, quota) + Haiku reviewer.

# Handoff, 2026-11-15 (#155: bspwalk no_eye region rule, branch claude/trainstation-face-visibility-fd5687)

## Done
- The untestable-region rule (`JobFinishOne`, `BareMaySee`) now asks each cluster's exact point hull after the k-DOP says "in front"; untestable faces are ray tested first and left for the next refinement level, `no_eye` only at the last level. d1_trainstation_02 (hrcs vistest BSP, `-profile hl2`): 19 faces visible -> hidden (1159, 5076-5081, 25511-25522), none the other way; 1160 now visible by a real ray instead of `no_eye`. Cost on d1: vis 25.4 s -> 37.5 s (master run twice for the noise), almost all in the level 2 candidate sweep of the 22 deferred faces; eyes 1.0 -> 1.6 s.
- Suites: bspwalk selftest (new h12), fixtures 31/31, eye cache 38/38.

## Not done
- Faces in front of an untestable mirror still get `no_eye` at level 0 (the mirror status path, `MirrorStatusPass` / `InFrontOfBareMirror`); safe direction, not measured.
- The grazing-ray false positives (439, 17947, 17950: rays slipping through the 1/32 occluder shrink mid-ray) are a separate fix, not started.

## Delegation log
- implement_single (glm-5.3, no_build, full repo snapshot): all three changes plus selftest; one MSVC error (`bool &` bound to an `unsigned char` element), fixed by the orchestrator (3 lines) instead of a relaunch.
- reviewer (Haiku): pass with nits; fixed by the orchestrator (review-fix size): the hull keeps every face violator instead of trusting a 1e-5 holds check (edge amplification), the inexact cap only on the merged list (thread-count independence), dead `BareRegions` removed, trace wording. Mirror-path gap left (above).
- review_single shop26: medium (tolerance accumulating over reductions) and low (thread dependence through the cap), both already closed by the Haiku-round fixes; note (trace of an empty set) fixed.
- review_single shop26 on f0727653: approve. HULL_SLACK's dihedral precondition documented. Left: a flat (no-hull) region point list is not capped per thread and each failed hull attempt welds in O(n^2) (a cost hazard on a huge flat cluster, not seen on d1); h12 does not exercise the flat / inexact branch. User asked to merge with no further reviews.

# Handoff, 2026-11-15 (#151: per-prop lighting routes, branch claude/gmod-lua-uv-testing-1dee84)

## Done
- VBSP `-proplightmap auto|vertex|explicit` (auto default; `-proplmrebake` an alias). A `generatelightmaps 1` static prop keeps its own per-texel lightmap when its UV islands do not overlap, is rebaked when they do (automatic rebakes stop at 4096 texels per side, no texture downscale), and goes to vertex lighting (0x100 flag, resolution 0) when the overlap is proven and the rebake is refused. A model that cannot be read or measured keeps per-texel lighting as before. Commits 93ff2664, ac0d03ce, ae694589. Test: `test_proplm_route_per_prop` (fails on the old binary). Explicit-rebake pak output byte-identical to the old build on gear01, fridge, dryer, barrier.
- In game on the Source SDK Base 2013 MP engine (Feb 2025 build) with `.agents/scripts/proplm_ingame_check.py`: auto routes gave 5 rebaked, rockcliff01b kept, fence01a to vertex. laundry_dryer001 renders dark and flat with its stock lightmap and correctly lit rebaked, at LOD 0 and at `r_lod 2`; concrete_barrier001a loses a dark seam stripe; fridge and gravestone look the same either way. Fullbright (no prop lightmaps), rebaked vs original inside the prop: mean 0.5 to 2.2 of 255 per channel. Kept lower LODs (r_lod 2) render without holes. This is the first in-engine check of the rebake output since #67/#68/#69/#126/#146, and the first outside GMod.
- Measured on the way: tiled-texture models were rebaked into enormous textures (fence01a 16x8 repeats, two 8192x4096 DXT5, about 45 MB of pak per model) and fence03a / exterior_fence001a had their albedo halved to fit 8192. Under auto they now go to vertex lighting; an explicit `proplm "rebake"` still does the old thing.

## Not verified
- How the engine lights a vertex-routed prop that also has `disablevertexlighting 1` (VRAD bakes nothing for it; the Warning says so).
- The SDK base ships no game DLLs: the in-game run used a scratch mod folder (gameinfo copied from the SDK's hl2mp, `game+mod` on its own folder, HL2DM's x64 client/server DLLs). Engine, materialsystem and studiorender are the SDK's.

## Delegation log
- scout (Haiku): VBSP/VRAD routing map; accurate, flagged the failed-rebake corruption and the UNCHANGED/FAILED ambiguity.
- implement_single (glm-5.3, no_build, on a 14-file extract repo since the full repo is too large for the container): the whole change plus test and docs, first try; built clean on MSVC, test passed.
- reviewer (Haiku) on 93ff2664: 1 major (vertex fallback + disablevertexlighting bakes nothing; real, resolved by warning/docs since it is the key's stock meaning), 5 minors (overlap proof from non-overlap refusals, -proplmrebake alias, 4096 message, counter before dict drop, test pinning): all fixed by the orchestrator (review-fix size).
- review_single shop26 on 93ff2664: approve, 1 low (same counter finding), 3 notes.
- review_single (round 3) on ac0d03ce: zero-area spanning triangle counted as overlap proof; fixed by the orchestrator (a6262c31).
- review_final on ae694589: GLM-5.3 approve with 2 notes (discounted, GLM wrote it), dgx lane_busy, Kimi stand-in request-changes (2 medium, 1 low). Past round 3, adjudicated by the orchestrator: failed proplm "1" conversions now count toward rebake padding, a too-long patched name skips routing, and the 16-tile span rule is documented as conservative rather than a proof (kept: vertex costs quality, never shows corruption). Not re-reviewed (round limit); proplm suite passes.
- The in-game harness was written by the orchestrator: it had to iterate against the running game (launch, -hijack timing, camera framing), which no container tier can do.

# Handoff, 2026-11-14 (worktree and branch cleanup, on master)

## Done
- All worktrees removed; every local branch deleted except master and vrad-overhaul (the vrad_nextgen / RTX VRAD prototype). Each deleted branch was checked against master by ancestry, `git cherry` and reverse-apply of its diffs.
- The one fix that never reached master: the Lock Trap deadlock fix (b6d0c07f, only on vrad-overhaul), cherry-picked as 348a3e2f. `GetThreadWork` no longer draws the pacifier inside the dispatch lock. vbsp rebuilt and compiled d1_trainstation_02_hrcs cleanly; vvis and vrad pick it up on their next rebuild.
- The other vrad-overhaul commits outside vrad_nextgen are on master in another form or moot (visibility.py is gone, VVIS has no GPU path, README rewritten).
- Unmerged experiments kept as local annotated tags, not branches: archive/lmregions-experiment-52 (WIP `-lmregions`; #52 closed 2026-11-15 with the carver retired), archive/adaptiveblocks-experiment-105 (#105 closed, not for merge), archive/staticprop-lightmap-rework (March UV-recompile prototype, superseded by the proplm rebake).

## Not done
- Nothing pushed: master is ahead of origin, the tags are local, and the merged remote branches (claude/issue-26, claude/issue-28, claude/vbsp-model-recompilation, the two bolt branches, claude/bsp-lightmap-chopper-redesign, Staticprop-lightmap-rework) still exist on origin.
- `src/utils/common/profiler.cpp` is in no project and still hard-includes nvml.h; the dynamic-load fix (7b3f4b82) lives only on vrad-overhaul. Delete the file or port the fix if anything builds it again.

## Delegation log
- No delegations: git triage plus a 30-line cherry-pick, done by the orchestrator. review_single shop26 on 348a3e2f: approve, three notes; the comment wording and a static lock applied by the orchestrator in the next commit and re-reviewed on shop26.

# Handoff, 2026-11-14 (#77: uphill slide climbs behind -exploits, merged on master)

## Done
- Branch claude/issue-77-slide-climb (7f38e383, d66741fd, 57074c45), merged into master. The user's decision: without `-exploits` a player cannot gain height along steep slides. Each slide node carries `graph.slideTop`, the highest feet height the flood shows the player can be at on it (-1e30 until reached, raise only). From a floor edge: floor top + step, at least the slide's bottom. From a slide: no rise, and the next node's bottom must be within a step. From an arc: launch top + jump rise (a slide source gives no jump). From water: surface + jump rise. From a ladder or ladder brush: its top + step. A rise re-queues the slide and relaunches its walk-off arcs (`m_Upgraded`). Arcs (`NodeTop` in bw_arcs.cpp) and eye fall columns launch from a slide only up to its level. `-exploits` keeps the old climb.
- Fixture f31_slide_staircase: four 63-degree wedges up to a 256u platform. Reached with `-exploits`; refused by default (it failed on the old build).
- d1_trainstation_02, hl2 profile, default run: the climbing nodes 33030 and 33042 are no longer reached; 23368 nodes reached; tier B 753 (764 before). With `-exploits` the tiers, sample count and ray count are identical to master.
- Faces 1159/1160 stay visible, now with reason no_eye: eye cluster 348 (region z 128-275) has the face in front, but none of its 663 samples are. That is the face pass's conservative rule for a bare region, not an eye. Face 1165 is visible by a ray.

## Not verified
- No corpus A/B of the default-run reach change beyond d1 and the fixtures.

## Next (#77)
- The slide-to-water and slide-to-ladder gates test the vertex's lowest point, not the height where it touches the slide: the special graph records no contact height (shop26, round 2, medium).
- Special launches (`REACH_LAUNCH`), seeds and `-vehicle-free` joins give a slide its full top.
- 1159/1160 no_eye: a sample-less region in front of the face keeps it visible. Decide whether the face pass should test that region's real eye pieces.

## Delegation log
- implement_single glm-5.3 (run issue77-slide-climb-20261114-124918-97e2, no_build): patch applied. The orchestrator then fixed three things in it: slide levels started at the slide's top, so the gate never fired (an error in the brief); the slide-to-slide gate the brief asked for was missing; an arc from a slide gained a jump rise.
- Review round 1 on 7f38e383: shop26 (request-changes: arcs not relaunched on a level rise, -tracenode text under -exploits, a dead REACH_TARGET branch, f31 docstring) and Haiku reviewer (relaunch, special-vertex entries, jump-edge level; its slide-floor staircase finding was dismissed because a jump climbs that staircase anyway). Fixed in d66741fd by the orchestrator (review fixes, about 60 lines).
- Round 2 on d66741fd: shop26 (comment: the contact-height gap was deferred to Next; the ladder-brush gate was fixed in 57074c45). Round 3 on 57074c45: Haiku reviewer, pass with nits, adjudicated (2u volume bloat accepted). GLM lanes were not used for review because GLM wrote the patch.

# Handoff, 2026-11-14 (stale-session merge sweep, on master)

## Done
- Merged into master: claude/issue-clearing-campaign-716af2 (f7055a82), claude/cost-measurement-b9390c (#122), claude/issue-100-options-6dd9d2 (#100), claude/issues-105-119-review-fe906e (#105/#119). HANDOFF and AGENTS.md conflicts kept both sides. VBSP and VRAD rebuilt; all seven suites pass.
- Wave 4 final review collected (dgx, GLM-5.3, Kimi): 9cfc19dd range-checks lower-LOD origMeshVertID in RasterizeMeshTrianglesIntoTexels and guards the empty qsort in the #127 check. The rest (dx90 lower LODs, VVD lookup lows) filed as #146 and #147 by the #105/#119 session (my duplicate #148 closed).

## Delegation log
- Orchestrator implemented 9cfc19dd: about 12 lines, review-finding fixes. review_single shop26 on it: approve, no findings.

# Handoff, 2026-11-14 (#77: d1 door panel, on master)

## Done
- 9434e6e1, 6c223d35: `FeetColumn` returns no piece when its prism reaches more than 0.01u past the floor polygon's XY box. A near-zero-area sliver node (d1 node 51038, prop top 2e-7u wide) built a prism 13,500u long whose eyes sat inside brush 1295. Selftest h1s (exact node 51038 vertices) failed first, passes now. d1 hrcs, hl2 profile: tier A 0 -> 100, tier B 402 -> 764. All six suites pass.
- `-traceeye x y z`: names the eye piece (source, node, vertices, node polygon at full precision) that emits a sample at a point.

## Not verified
- No corpus or other-map A/B of the prism guard beyond d1 and the suites.

## Next (#77)
- 1159/1160 are still visible (hl2 profile, CPU face pass): eyes at (-2238,-1700,466) on street node 11031 and (-2624,-1240,328) on node 5546, raised by fall columns. 438u rise = z 381 + jump apex: the launch is the top of the uphill slide-edge climb on props 2253-2257 (`SlideExitAllowed` + per-node reach credit). User decision 2026-11-14: uphill slide chains are surfing, behind `-exploits`. Fixing that is the next step.
- Under the gmod profile the store roof (node 14389) is also reached through that climb and through arcs that need gmod's base-class speeds (run 400 / sprint 600; sandbox is 200 / 400).

## Delegation log
- Orchestrator implemented it: the fix is about 20 lines found while tracing (diagnostic plus guard); writing a brief would have cost more. review_fast on 9434e6e1 (shop26 lane_busy -> deepseek-flash stand-in, glm-flash): five lows; fixed the vacuous h1s assertion (both agreed), left the -traceeye debug-print lows. review_single glm-flash on 6c223d35: approve; its note that the box check does not fire for h1s is contradicted by the pre-fix run (1 piece -> 0 with only the guard added).

# Handoff, 2026-11-14 (#132: -keepstalezip, branch claude/issue-132-analysis-3d3a19)

## Done
- 89502213: `LoadBSPFile_FileSystemOnly` loads the pak lump with no version check (it asked for 1; the toolchain writes 0), so `vbsp -keepstalezip` works. Built on the dev box. `proplm_stale_vtf_check.py`: the base build exits 1 on the `-keepstalezip` case and the fix exits 0, keeping the old pak (`0.vtf` with the same CRC, cubemap defaults, `stale.txt`) and dropping the stale `proplm/1.vtf`. All six suites pass.

## Not merged
- The branch is not merged to master or pushed.

## Delegation log
- Orchestrator implemented it: one changed line, smaller than a brief. review_fast on 89502213 (shop26 + glm-flash): three lows, all pre-existing. Not fixed: the pak load skips `ActivateByteSwapping` (benign, PC-only). Rejected: "mapRevision reset to 0" (`LoadMapFile` sets it from the VMF afterwards, map_shared.cpp:52).

# Handoff, 2026-11-14 (#122: render cost of the thin-portal pairs)

Branch `claude/cost-measurement-b9390c`, cut from fc306f0f; not merged.

## Done
- **#122 measured, recommendation: leave VBSP as it is (option 1).** `docs/vbsp_sliver_measurements.md`, last section. Pairs seen only through portals under 1 unit wide add 0 to 0.89% of the faces a cluster's PVS draws on average (0.03% on fightspace, upper bounds: no frustum). Culling them breaks clusters that depend on them: on l4d_smalltown01_caves three sliver clusters see only themselves, and on d1_trainstation_02_hrcs a real room (cluster 464) loses 71% of its faces.
- New tool `experiments/prtvis/pvs_render_cost.py`: two vvis outputs of one map, per viewer cluster leaves, faces, triangles, displacements and static props drawn, and the extra. `sliver_stats.py` gained `read_bsp` (refactor only).
- The #104 compiled maps, gm_fightspace_redux (`fs_novc`) included, were found in an old session scratch folder and copied to this session's (`%TEMP%\claude\...\scratchpad\m122`); both are temp and may vanish.

## Not verified
- Nothing in game; vvis timing not comparable (shared box); frame cost not timed.

## Delegation log
- impl (Sonnet): wrote `pvs_render_cost.py`, one attempt, acceptance passed (pair counts match #104, self-compare all zero). Started at impl, not `implement_single`: it had to run against map data outside the repository.
- reviewer (Haiku): pass with nits, independent recount matched every number; the compressed-lump refusal and doc nits fixed in 980374bd, which review_fast approved (both legs).
- review_fast (shop26 + glm-flash) on 4b1c1e27: three static highs/lows on BSP struct layouts (texinfo size, PVS offset stride, prop dictionary), all wrong against the data; one true low in pre-existing `pairs_only_in` (directed difference, harmless on a symmetric PVS), not acted on.

# Handoff, 2026-11-14 (#100: what replaces func_viscluster)

Branch `claude/issue-100-options-6dd9d2`, cut from master fc306f0f. Not merged, not pushed. The user leaned to option 3 (document), asked to try options 1 and 2, and to keep 1 if fruitful. Results and guidance: `docs/visclusters.md`.

## Done
- Baselines on fightspace3_unittest with and without its 208 visclusters, and on three stock HL2 maps. Dropping visclusters costs lump size (45 KB to 3.67 MB), not triangles; `-blocksize 0` takes the viscluster-less map to 848 clusters and 175 KB.
- Option 1 measured, not built: `.agents/scripts/vis_row_merge_stats.py`. Identical-row merging saves 1 to 12% of the lump. A tolerance merge is a real size-for-culling trade but loses to `-blocksize 0` on the open map.
- Option 2 built, measured, reverted: `-autoviscluster` is at 49996fc6, reverted by 097d77c6. Small gain, 5 to 6% more expected triangles on two of three HL2 maps.
- Option 3: `docs/visclusters.md`, a README line, the script's AGENTS.md entry.

## Not verified
- Nothing was loaded in game.
- The few leaf pairs the option 2 compiles lost against the unmerged ones were not traced to a cause.
- Only one open map was measured.

## Decisions nobody has confirmed
- Option 1 judged not fruitful (orchestrator's call from the numbers). #100 is left open for the user to close.
- Follow-up filed: #136 (`node_t::side` dangles in VBSP).

## Delegation log
- scout (Haiku): accurate and useful; it flagged that the worktree binaries were copies, and the stale HANDOFF note on #93.
- impl (Sonnet), option 1 script: started at impl, not `implement_single`, because the script had to be checked against compiled BSPs that are not in the repository. One pass; size model residual 0; it cross-checked every routine against a naive reference unasked.
- impl (Sonnet), option 2 in VBSP: started at impl for the same reason (MSVC build and local map compiles inside the loop). One pass, 90 minutes. It found the briefed rule matched nothing and that `node_t::side` dangles, adapted, and said so. The brief's design error was the orchestrator's.
- review_fast on the script and notes (extract repo): glm-flash approve with two lows (a zero-division guard, one loose sentence), both fixed; it re-derived the compression, layout, clustering and lossless claims against its own references. shop26 (ran the pure functions, no real files) request-changes with a high, a medium and a low, all three rejected on checking: the `.prt` VBSP writes is one line per portal and `--adjacent-only` ran on the real file; `ColorRGBExp32` is 4 bytes, so the version 0 leaf is 56 bytes as coded; the largest identical-row group has 171 members, so 170 removed is right. The two-line fix commit 8f60a859 was not re-reviewed.
- Orchestrator (Fable): baselines, docs, the commit and revert.

# Handoff, 2026-11-14 (second look at #105 and #119: the VBSP block grid)

Branch `claude/issues-105-119-review-fe906e`, cut from master fc306f0f. Not merged, not pushed. The user asked for a second opinion on #105 (adaptive grid, rejected) and #119 (default 2048?).

## Done
- Measured twelve maps; tables and reading in `docs/vbsp_block_grid.md`. Short form: a coarser grid never tightens the PVS. Against 1024, 2048 is the same on nine maps (inside the 3 % that grid position alone moves) and shows 7 to 13 % more static props in view on the three open maps with occluders (d2_coast_03, d1_canals_07, d1_canals_11). The "2048 has fewer triangles in view" result behind #119 is fewer cut faces (real, up to 18 %, a few thousand triangles) plus a viewpoint weighting that follows the largest leaf. The "2048 makes exact vvis 2 to 4 times slower on trainstation_03" result is a lottery on where the grid lines fall; it hits stock 1024 at three of six positions (#135).
- A correction made inside this session: the first floor-weighted tables counted sky, nodraw and water faces as floor (40 to 80 % of the upward face area), which overstated the effect (coast_03 read +26 % where +5 % ground and +13 % props is right). The doc and the tool carry the corrected definition; the earlier numbers went to the user in chat and were corrected there.
- `game/bin/x64/pvs_cost.py`: a floor-weighted viewpoint (`floor_*`) beside the volume-weighted one, and static props counted as props in view.
- `.agents/scripts/blockgrid_sweep.py`: compile, vis and measure a set of grid variants per map; `--reuse`, `--remeasure`.
- `vbsp_lmo`: `-blockoffset X Y` (moves the grid lines, a measuring aid) and `-blocksize 512` (was 1024 and up). The stock grid compiles to the same BSP and `.prt` as the main checkout's build on d1_trainstation_03 and d2_coast_03.

## Decisions nobody has confirmed
- #119: the recommendation is to keep 1024. The issue is still open for the user.
- `-blocksize 512` is accepted and `-blockoffset` ships as a documented flag. Both are off unless asked for.
- No adaptive grid is proposed. The reasoning is in the doc's last section.

## Not verified
- Nothing was looked at in game.
- The floor-weighted viewpoint counts roofs and ground outside the playable area; a bspwalk-reachable weighting was not built.
- Why one grid position makes exact vvis five to ten times slower on d1_trainstation_03, and why d2_coast_11 takes 1015 s at stock 1024 against 50 s at 2048. One position each for the ten maps outside trainstation_03 and coast_03.
- No picker script was written; the doc says what it should rank by.

## Delegation log
- No implementer delegations. The orchestrator (Fable) wrote the sweep script, the cost-model changes and the two vbsp flags (about 300 lines) itself: each piece was shaped by the result before it (the offset flag by the first table, static props by the offset runs, the floor weighting by the prison_05 outlier), against live builds, the HL2 map pack and a game install the container does not have.
- reviewer (Haiku) on fe4bc288: FAIL, one valid finding (the 512 change moved the default block range, so a map with its lower edge exactly at -15360 compiled differently with no flag) and eight minor ones, six of them fixed in 2deadee9. It also noticed the one areaportal leak in the work files. Accurate throughout; it ran the cost tool and a range simulation.
- review_fast round 1 on fe4bc288 (extract): shop26 and glm-flash both finished, 33 and 27 minutes. Both raised the same default-range defect and the stripper's quoted braces (glm-flash ran it: a material name such as `metal/{railing01a` made it drop entities), already fixed by then. New from them: a reused result did not record its arguments (fixed). Their "could not verify" notes about sky faces and displacement areas led to the floor correction above; neither stated it as a finding.
- review_fast round 2 on 4b65acd8 (extract): both finished, 22 and 40 minutes. Nothing on vbsp.cpp. glm-flash: three lows it had run (an unclosed quote makes the stripper eat entities; the classname match reached into nested blocks; an unchecked texinfo index), all fixed in c0eafe7d. shop26: the same texinfo low, and one high, "strip_visclusters never strips", which is wrong: it fed entities as bare brace blocks (the BSP entity lump form). On real VMFs the stripper removes exactly the viscluster entities (d1_trainstation_04 10 of 1187, d2_coast_07 3 of 1615, d2_coast_10 5 of 1529). Not acted on.
- review_fast round 3 on c0eafe7d (extract of the fix diff, with the VMF form spelled out in the prompt): both finished, 25 and 14 minutes, one low each, both run by the reviewer and neither reachable from a VMF (a key literally named "func_viscluster"; a file that opens with a bare brace). glm-flash fuzzed 4000 VMF-form cases with no mismatch. Third round, so adjudicated here: both closed in the last commit by reading key and value as a pair and clearing the flag on every return to depth 0, checked on the three real VMFs above and on both reviewers' inputs. That commit is not itself reviewed.
- Work files: `game/bin/x64/unit_test/unit_test_output/blockgrid/` in this worktree (ignored).

# Handoff, 2026-11-13 (wave 4: prop lightmap leftovers, built and checked on Server1)

Same session and branch as wave 3 (`claude/issue-clearing-campaign-716af2`), cut from master c39c3201. Merged to master at 217acae5 (tag `pre-wave4-merge` before it) and pushed on 2026-11-13 at the user's word; merged master builds with 0 errors and passes all six suites on Server1. `review_final` (dgx, glm-5.3, Kimi hedge) on the merged range was collected 2026-11-14: fixes 7c3f0bc7 and 9cfc19dd, the rest in #146 and #147. The user asked to keep compute off the dev box, so every build and tool run for this wave happened on Server1 through `.agents/scripts/server1.sh`.

## Done
- **Server1 as the build and test box.** `server1.sh setup | sync [rev] | run '<cmd>' | fetch`: a clone at `C:\Dev\semt\repo`, synced to any commit (pushed or not), full build in about 40 s, all six suites pass there. Twelve harness scripts had `E:\Steam` as a literal; their default game dirs now follow `SEMT_STEAM_COMMON`. Limits: no HL2DM client (the SDK Base 2013 `hl2mp` stands in, set as `PROPLM_TEST_GAME` and `LMOPT_TEST_GAME`), no Black Mesa or other corpus content, and its GTX TITAN X does not run the CUDA kernels (bspwalk reports 0 GPU checks, VRAD bounces on the CPU). `pytest` was installed there with `pip --user`.
- **#126** fd0511bd, then b1cb00f5 (`vradstaticprops.cpp`): the per-texel bake also rasterizes the lower LODs a model still draws. An inside sample from a lower LOD replaces a margin sample; LOD 0's inside samples are never replaced. Texels inside a lower-LOD triangle and no LOD 0 triangle that were never listed for lighting: laundry_dryer001 971 of 3,516 after the first patch, 0 after the second; gear01 2,188 to 0; gear02 1,542 to 0; prison_wallpile002a 281 to 0; kitchen_fridge001a 512 to 0. refrigerator01a (no kept LODs) bakes byte-identically to the old build. Texels farther than one texel from a newly covered one are byte-identical old against new; the 12 to 66 texels per model that differ are the newly covered ones and their neighbours through the encoder's 3x3 filter.
- **#131** ef4f2554 (`vradstaticprops.cpp`): bounded VVD path, heap hull points, and the VVD beside the MDL first when its checksum matches, as VBSP does since #128. Checked with a Counter-Strike: Source prop copied under another name into a scratch game dir: the old VRAD exits 1 with "Unable to load vertex data"; the new one lights it, and the result is byte-identical to the same model under its own path.
- **#116, second half** 4fef4bab (`proplm_uv2.cpp`): VBSP removes `materials/maps/<map>/proplm/<id>.vtf` entries whose id no prop carries. After `-onlyents` with one of two props removed: the old VBSP keeps both VTFs, the new one removes the stale one and says so; with every prop removed both go; with the VMF unchanged nothing is removed.
- **#127 follow-up** 4fef4bab (`proplm_rebake.cpp`), from the wave 3 final review (GLM-5.3, Kimi and dgx all raised it): a model whose dx80 and dx90 VTX files differ is refused unless both draw the same LOD 0 triangles. Rebake pak lumps on the fixture models are unchanged.
- One constant for the rebake's "LOD switched off" switch point (`src/public/proplm.h`), used by both tools.
- New check scripts (1f13da69): `proplm_ppl_ab.py` (old and new VRAD on one BSP, texel by texel, with a coverage model that predicts VRAD's own counts exactly), `renamed_model_check.py`, `proplm_stale_vtf_check.py`.
- Suites on Server1 at the final commit: proplm 6 passed, lmoptimizer 101 passed; full build 0 errors. All six passed at fd0511bd.
- Wave 3's `review_final` collected: GLM-5.3 one low, Kimi one medium (the same rebake LOD 0 gap, fixed above), dgx one medium (VRAD's VVD lookup, which is #131, fixed above) and notes. Not acted on from dgx's notes: the fixup-applied VVD copy keeps header fields for blocks it does not carry (only the hull reads it); a too-long dict name is refused after a `-forcedynamicpropsasstatic` recompile may already have embedded the model.

## Not verified
- Nothing was looked at in game: lower-LOD lighting, the renamed model, the cleaned pak.
- GPU bakes: Server1 bakes on the CPU, so #126 was not run through the GPU path. The sample generation it changes is shared by both.
- #131 with a VVD beside the MDL whose checksum does not match (should fall back to the internal name).
- The #127 refusal has no model that triggers it.
- The dev box binaries are not rebuilt for wave 4. Run `bash .agents/scripts/worktree_build_setup.sh --build` in the main checkout before using them.

## Decisions nobody has confirmed
- **#126 also changes ordinary static props**, not only rebaked ones: any per-texel prop whose lower LODs reach texels LOD 0 does not. Of six stock props tried, radiator01a gained 467 lit texels and trashdumpster01a 44; texels already lit did not change. Kept, because those texels were black before. It costs one more rasterization pass per drawn LOD (not timed).
- **#116, first half, is still open**: should a converted proplm prop honour `lightingorigin` (it would flatten per-texel lighting) or keep the warning? The issue stays open for that.
- The pak cleanup treats the whole `materials/maps/<map>/proplm/` folder as the tool's: anything there that is not `<id>.vtf` for a current id is removed.
- After `-onlyents`, `vrad -fast` writes no prop lightmaps, so kept VTFs can belong to an earlier layout (a warning is printed). Dropping the whole folder under `-onlyents` would be stricter; not done.

## Next
1. #132 (`-keepstalezip` fails on every BSP, since the initial import) and #133 (unsynchronised first VVD load on VRAD's lighting threads; two reviewers, not reproduced).
2. #121 (float against double vvis timing on a quiet machine): Server1 is quiet and has the SDK game dir, so it can run there now.
3. A VBSP access violation was seen once on Server1 with a scratch game dir that mounted no material VPKs, on the old and the new build; dumps are in `C:\Dev\semt\verify\crash`. Not isolated, not filed.
4. Research and design: #97, #98, #99, #101, #102, #54, #50, #15 last. Questions for the user: #100, #119, #122, #39, #77, #38, and #116's lightingorigin.
5. `run_compare_tests.ps1 -Tool vvis`: the `trainstation_02` test still looks for d1_trainstation_02_hrcs.vmf in the wrong folder; the `.ps1` harnesses still carry `E:\Steam` literals.

## Delegation log
- scout (Haiku) x3: accurate; the rebake scout established that VRAD writes the proplm VTFs and VBSP's `Proplm_WriteGameLump` is the place to clean them.
- `implement_single` glm-5.3, `no_build`, x3 in parallel from an extract: #131 and the rebake/pak change compiled on the first Server1 build and behave as briefed. #126 compiled and was safe but lit only half to three quarters of the texels it should (first touch decided a texel). Escalated once.
- impl (Sonnet), verification on Server1: wrote the three check scripts and found the #126 shortfall by measurement; also showed the base VBSP already had #128, that stock HL2 models cannot test #131 (every internal name matches its path), and #132.
- impl (Sonnet), #126 second tier: fixed the claim rule in one pass against the measurement; never-listed went to 0 on all five models.
- reviewer (Haiku) on f828ce8e..fd0511bd: FAIL on #126, with a replica of the claim rule; this was right and the two third-party lanes missed it. Its other items: comment corrections and the shared constant (done), a dangling thread-local (done), #133.
- review_fast round 1 (shop26 and glm-flash both ran): approve, approve, by reading. shop26's low (stale docs) is fixed; glm-flash's low (VRAD reads only the dx80 VTX for the drawn test) is left as a corner case that needs a hand-made VTX pair.
- review_fast round 2 on fd0511bd..d85386de (shop26 and glm-flash both ran, each with a replica of the claim predicate): approve, approve, no findings. This is the final code sha.
- Orchestrator (Fable): `server1.sh`, the harness path change, applying patches, adjudication.

---

# Handoff, 2026-11-13 (wave 3: review leftovers and static prop bugs)

One session, branch `claude/issue-clearing-campaign-716af2`, cut from master 93028e29. Five batches on disjoint files, built and checked together in this worktree. Merged to master at 343dbaf7 (tag `pre-wave3-merge` before it) and pushed on 2026-11-13 at the user's word; merged master builds with 0 errors and all six suites pass. `review_final` (dgx and glm-5.3) on the merged range was still running at the push; its findings go in as follow-up commits.

## Done
- **#120** 7212d4f8 (`portals.cpp`): a portal whose two split pieces are both tiny is freed (it leaked); `-v` prints "N tiny portal pieces culled" per tree. The issue's first suggestion was tried and dropped: giving the portal the clipped piece when one side is tiny moved 7 of 3,018 portals on d1_trainstation_02_hrcs (a repeated point, two sliver edges) and changed faces and vertices (20 lumps there, 17 on fightspace3_unittest). With the commit as it is, both maps are byte-identical to the build before it, `.prt` included.
- **#124** closed without a change: 8da6a1fb (wave 2 G) already zeroes the dispinfo padding.
- **#123, #118, #117, #125, #128** e2dfef9d (`staticprop.cpp`): a prop_static model name of 128+ characters is refused with one warning per name; hull points are on the heap; `CacheVertexData` caches the LOD0 vertex list with VVD fixups applied, so each mesh's hull is built from its own vertices; the SMD writer goes through skin family 0; the VVD beside the MDL is used when its checksum matches the MDL, else the internal-name path as before (`FindVvdPath`, one helper for the check and the loader).
  - HL2DM corpus (2,225 models) against a baseline from the build before: no change.
  - Black Mesa (8,559 models), before and after: exactly the 17 models #128 lists went from refused to placed; nothing else changed class.
- **#127** 042f7a29, 58892a02 (`proplm_rebake.cpp`): lower-LOD decisions gather from both VTX files; a model with one file, or two byte-identical ones, takes the old path. `proplm_rebake_ab.py` old against new: pak lumps byte-identical.
- **#129** f391ad92 (`vradstaticprops.cpp`): each model's UV overlap is measured once on the main thread before the lighting threads start. The addon's modelscale message no longer says the bake ignores it.
- **#130** af92048a, dcfe4105, 5aa5263c, 56d257e4 (`vvis.cpp`, `docs/vbsp_sliver_measurements.md`): `-radius_override` refuses anything that is not a positive number (before: `0`, `abc`, `-5` each gave 0 visible portal pairs and no warning); the `-mpi` branch matches only the old VMPI names and takes a value only for the six that had one; `-mergeflow` measured against 70a81a33: d3_c17_02_camera gains 2 cluster pairs, l4d_smalltown01_caves 44, none lost, and with the plane fallback disabled both flows are byte-identical to 70a81a33, so #110's cleanup itself moved nothing; the write-up's answer sentence and tables are corrected.
- New: `.agents/scripts/worktree_build_setup.sh` (copies the untracked libs, DLLs and test maps into a fresh worktree, generates the projects, builds all or one project). A full build here takes about a minute.
- All six suites pass on the final build (selftest 177; lmoptimizer 101; proplm 6; vvis_sightline 4 cases, the new one checks option parsing by exit code and whether the map was reached).

## Not verified
- Nothing was looked at in game.
- #123: no map with a 128-character prop_static name was compiled; the guard was traced by three reviewers.
- #117: no before-and-after of leaf lists for one of the 174 stock props with reordered fixups. The corpus loads all of them without error.
- #125: no model with a non-identity skin family 0 was found to compare SMD material names.
- #129: no compile with several instances of one overlapping model to count the warnings.
- #127: no model whose dx80 and dx90 differ exists to test with.
- gm_fightspace_redux rows in the sliver write-up are from the 2026-11-12 run (its compiled files are gone).

## Decisions nobody has confirmed
- #120 is closed with the unclipped winding kept (stock behaviour), on the measurement above.
- #128: which VVD the engine loads for a renamed model was not confirmed from engine source or in game; the evidence is that the 21 shipped models work in their games and each has an intact, checksum-matching VVD beside it.
- `-mpi_file`, `-mpi_filebase` and the `-mpi_Patch*` options are now unknown options (VMPI put them on worker command lines itself; vvis never accepted `-PatchHost`). An unknown `-mpi…` name prints usage instead of being ignored.
- Review notes left alone as corner cases: a second word after a value-taking `-mpi` option can become the map (invalid command, as before); the rebake's texture sets ignore a material drawn only by the other VTX file's LOD0 (studiomdl does not write such pairs); the `-forcedynamicpropsasstatic` rotation fallback takes the VVD beside the model without the checksum test.

## Next
1. Still open from the review leftovers: #126 (texels only kept lower LODs use are unlit; same file as #129, so it waited), #116 (lightingorigin decision, stale proplm VTFs after `-onlyents`), #121 (timing on a quiet machine).
2. Research and design: #97, #98, #99, #101, #102, #54, #50, #15 last.
3. Questions for the user: #100, #119, #122, and session I's #39, #77, #38.
4. `run_compare_tests.ps1 -Tool vvis`: the `trainstation_02` test still looks for d1_trainstation_02_hrcs.vmf in the wrong folder.
5. #131: `src/utils/vrad/vradstaticprops.cpp` has the same unbounded `strcat` VVD path (about line 2914) and `_alloca` hull (about line 488) that VBSP had, and looks the VVD up by internal name only, so check it on the models #128 now places.

## Delegation log
- scout (Haiku) x3, one per GLM brief: accurate file:line facts; the static prop scout also noted that line 944 in the issue text is not a name guard and found the vrad twins in Next 5.
- `implement_single` glm-5.3, `no_build`, from a 2.8 MB extract (the full repo snapshot does not unpack on s1), three runs in parallel through tpr-courier: static props (21 KB patch), VRAD overlap, rebake LODs. All three applied cleanly, compiled with 0 errors on the first host build and passed their checks. No escalation.
- impl (Sonnet) in its own worktree, #130: started there, not at `implement_single`, because item 3 is a measurement against an old build and items 1 and 2 were to be shown by runs. One pass, no escalation. It found the two real maps in an old session scratchpad.
- Orchestrator (Fable): #120 (17 lines, needed compile-and-compare), the review fixes, merges.
- reviewer (Haiku) on 93028e29..875a899b: pass with nits, 13 items, several by replica. Acted on: radius square, dead threaded guard and two wrong comments, message pins in the new test, setup script path comparison. It and glm-flash both raised the rebake's replacement scan bound (fixed, 58892a02).
- review_fast round 1 (shop26 and glm-flash both ran): approve, approve. Round 2 on the fixes: approve, approve; one low from both (a constant's name in a message), fixed in a4460d0f, which is four lines of message and docstring and was not sent round again.
- For the GLM-written changes the glm-flash leg is discounted; shop26 and Haiku are the second opinions.

---

# Handoff, 2026-11-12 (wave 2 merged; review follow-ups)

Coordinator's record. The sessions' own sections follow below, each as its session wrote it; where they say "not merged", this section is the newer word.

## Done
- Wave 2 merges on master, at the user's instruction to merge each branch as it finished: K 9c718cd6 (detail props #113 #111 #112), G 5e584c42 (threaded block pass #103; #105 closed by measurement), H 78528488 (VVIS cleanup #110; #104 closed by measurement), J c5412415 (prop lightmaps #56 #61 #69 #68 #67, refs #64). Tag `pre-wave2-merge` is the master before K. Conflicts: this file and the Scripts list in `AGENTS.md`, both sides kept. **Pushed to origin on 2026-11-12 at 51cb9eeb** (the user's call), with everything listed in this section; that closed #56, #61, #67, #68, #69, #103, #104, #105, #110, #111, #112 and #113. #64, #77 and #38 stay open as intended.
- Session I merged last, 2e6f36d6 (bspwalk #47 #114 #41 #44 #43 #37 #36 #48 #85; refs #115 #50 #77 #38 #39), after the push above, and pushed in its turn on 2026-11-12 at 69a81254 (the user's call); that closed #114, #36, #37, #41, #43, #44, #47, #48 and #85. #115, #50, #77, #38, #39 and #64 stay open as intended. Tag `pre-wave2i-merge` is the master before it. On that build (full rebuild, 0 errors): all six suites pass (selftest now 177 checks, 38 GPU-only), the HL2DM corpus is unchanged against its baseline, and `-threads 1` against `-threads 8` is still identical on fightspace3_unittest. Its bsplib change reaches every tool: a BSP whose lumps or game sub-lumps lie outside the file, or whose lump is longer than its fixed array, is refused at load (7 of 2,641 installed maps by its scan; details in its section).
- Not merged, on purpose: `claude/wave2-105-adaptive-experiment` (G's experiment, marked do not merge).
- On the merged build (`createallprojects.bat` then a full build, 0 errors): all six suites pass (selftest 175; fixtures 29 of 29; lmoptimizer 101; proplm 6; vvis_sightline 3 of 3; vvis_mergeflow 2 of 2). `bsp_lumps.py repro` with `-threads 1` against `-threads 8`: fightspace3_unittest 4 compiles and d1_trainstation_02_hrcs 2 compiles, all identical. On these maps the block pass is 0.2 to 0.3 s of a 6 to 7 s compile, so the wall time does not move; G's own figures on larger maps are in its section.
- VBSP hardening from the wave 1 final review, five commits (e6e8a516, 630933d8, 99a698dd, cc0e97a1, 02bcf5c0), three gate rounds, closed: the `-forcedynamicpropsasstatic` flag-patching fallback validates the VVD it rotates (header, blocks after the header and inside the file, not overlapping) and drops the prop when the file is bad or missing, instead of writing out of bounds or embedding a half-converted model; `LoadStudioModel` no longer reads the magic of a file under 4 bytes; the SMD writer clamps the bone count; the failure path removes its physics SMD; `Proplm_LoadVvdVertices` requires the vertex block to start after the header. Left as is: the fixup table offset has the same loose bound (in bounds, wrong data from an already invalid file).
- `game/bin/x64/prop_corpus_check.py` (035b6fbd through 365a1293, three gate rounds, closed): feeds every mounted model through VBSP's `prop_static` path, fails on anything refused, crashing, unexplained or unread, compares against an earlier report (`--baseline`), mounts another game's files on a working game directory (`--content`), and checks VBSP's static-prop verdict against each MDL's header flag. Results:
  - Valve content (HL2 Deathmatch 2,225 models, Counter-Strike: Source 3,817, Day of Defeat: Source 3,009): none refused by validation, none crashing, flag check 0 disagree. Rerun on the final build with baselines: unchanged.
  - Nine other content sets through `--content` (about 26,000 models; the implementer's runs): **two shipped Black Mesa models were wrongly refused** by #70's name check (66-character internal names; stock VBSP places them). Fixed in 1581b83a, which also bounds the VVD path the stock collision loader built with `strcat` into 260 bytes; both models are placed on the main checkout's build. 21 models across four games are dropped because the VVD is looked up by internal name (#128; stock aborts the compile on them). One Black Mesa model exits VBSP inside the physics library, as stock does. The final review's two specific worries (fixup coverage, material index bound) found nothing.
  - Not covered: workshop `.gma` files. The user's `models/legoj15/pneuma_sword.mdl` is studio version 49, which this VBSP does not read.
- Python review fixes, two gate rounds, closed: ba80f5c0, 300b72d0 (`vbsp_chop` without recursion, with a no-progress guard), b8b2efc5 (`vis_simulator.py --max-lightmap-dim`).
- `bsp_lumps.py diff` (9bf40fd4) now also compares the whole file; `-threads 1` and `-threads 8` BSPs have the same sha256 on both test maps.
- `review_final` on the merged wave 2 VBSP range (G + K): dgx and Kimi (stand-in for glm-5.3, refused by the quota gate; $0.70). No race found in the threaded block pass; the detail prop fixes read as correct. Both raised the areaportal-in-water fixup change (see decisions); the `bsp_lumps.py diff` looseness is fixed; not acted on: zeroed per-block node statistics in the threaded log, and Kimi's static claim that a hand-packed material named `*_wvt_patch` would be mistaken for a generated one under `-onlyprops`.
- #34 closed by session I's measurement (binning is 0.003 s of a 240 s vis stage).

- Gate on 1581b83a, closed: reviewer (Haiku, with a replica) pass with nits; shop26 and glm-flash approve. All three noted that `BuildVvdPath` refuses a name over 248 characters though a few more would fit; left as is and documented (8077acf3, 51cb9eeb).
- `review_final` on the prop lightmap range (J), complete: glm-5.3 approve (it compiled `uvoverlap.cpp` alone, fuzzed about 17,000 cases and checked the #67 renumbering on 3,000 random models), Kimi approve with no findings, dgx comment with two lows. Nothing acted on in code; #129 holds dgx's unsynchronized lazy overlap analysis in VRAD and the smaller notes.

- H's own final review finished after its session ended and was collected here: Kimi's two findings were already handled by H in 51182199; the dgx leg (one medium, three lows, notes; all static) is filed as #130. The item to act on first is `-radius_override` accepting 0 or garbage and writing a near-empty PVS without a warning. dgx also points out that `-mergeflow` output changes on maps with a first-three-degenerate portal (the same fix the default flow got, unmeasured), and that the sliver write-up's headline is true by construction; #104's conclusion stands on the thin-portal table.

## In progress when this was written
- Nothing. Every wave 2 session has finished, is merged and pushed, and every review launched for either wave has been collected.

## Next
1. #130 (VVIS follow-ups from H's final review), #128 (VVD looked up by internal name) and #129 (VRAD lazy overlap analysis) are the review leftovers worth a session.
2. Wave 3 has no plan yet. Held from the original grouping: #99, #98, #97 (research, now that #103 is in), #101, #102, #15 last; #100, #119 and #122 are questions for the user.
3. Decisions session I left for the user: #39 (sample budget), #77 (is the rooftop reach legitimate), #38 (fall columns); what is left of #50 and #115 is listed on those issues.
4. `run_compare_tests.ps1 -Tool vvis`: the `trainstation_02` test looks in `bsp_unit_tests`; the file is in `unit_test_maps`. Fix the path or the manifest, then run the production tests on a quiet box.
5. Done 2026-11-12 at the user's word: the eleven wave sessions are archived and all thirteen worktrees are removed (ten session worktrees, `wave1-bspwalk-b`, two implementer worktrees). Branches are kept; all are merged except `claude/wave2-105-adaptive-experiment`, which is kept on purpose.

## Decisions waiting for the user
- From H: portals whose first three points are collinear are now opened, so the default PVS gains pairs on maps that have one; the sort tie-break adds one pair on ddd_market. #122: cull portals under about one unit wide?
- From G: default thread cap 8; #119: make `-blocksize 2048` the default? Also from G, confirmed by two final reviewers: the threaded block pass applies every block's areaportal-in-water fixup before any block runs, so output can differ from the old serial result when an areaportal spans blocks (single-pass builds: `-noopt` or leaked maps). New thread counts agree with each other; no map checked hit it.
- From J: the rebake refuses a material with a texture key it does not rebuild; modelscale applies to the proplm bake.
- Hardening: under `-forcedynamicpropsasstatic`, a model whose VVD beside it is bad or missing is now deleted with a warning.
- Wave 1's unconfirmed decisions are listed in the section "wave 1 merged into master" below.

## Delegation log
- impl (Sonnet), VBSP hardening: three passes in one worktree. Pass 1 met the brief; the brief (mine) did not require the blocks to lie outside the header, and the Haiku gate found that hole by tracing it. Pass 2 confirmed it by running the reviewer's 92-byte file (0xc0000005 on the pass 1 build) and fixed it; pass 3 added the no-VVD refusal two reviewers asked for. Good reports: before and after for every crafted input.
- impl (Sonnet), `prop_corpus_check.py`: first pass ran the corpus and also read every file to check the two claims independently. Its bisect treated "VBSP cannot start" as a crash in every batch (found when Fortress Forever cost 2,162 runs in six minutes); fixed with a canary compile on request. Exit-code holes found by the gate are with it now.
- reviewer (Haiku) x4: found the `vbsp_chop` hang (ran it), the header-overlap hole in the hardening (traced; a run confirmed it), and the corpus tool's exit-code holes (ran them). On the hardening, glm-flash approved the same diff after a 3.6M-case fuzz replica that missed the hole.
- review_fast x5 from extracts. shop26 was `lane_busy` on four of the five; deepseek-flash stood in twice. glm-flash and deepseek-flash both raised the unblamed-batch exit code on the corpus tool; glm-flash's claim that `--explain` reads headers at the wrong offsets is unverified and looks wrong against `studio.h`.
- Merges, builds, suites and the three Python fixes by the orchestrator (Fable).
- Later the same day:
  - impl (Sonnet), hardening, passes 4 and 5: the round 2 leftovers (overlap refusal, one size, wording), then the Black Mesa name fix, where it also found the unbounded `strcat` in `CacheVertexData` by reading every consumer of the name. No escalation in five passes.
  - impl (Sonnet), corpus tool, passes 3 to 6: `--content` and the nine content runs (it compared each refusal category against Valve's own vbsp.exe, which is what separated the two real over-refusals from the rest), the two gate rounds of exit-code fixes, and the flag cross-check it proposed itself. No escalation.
  - reviewer (Haiku), three rounds on the corpus tool, FAIL each time on a reproduced exit-0 path (refusals classed "other"; a crash that passes on retry and an unlistable folder; an unreadable header in the flag check). The last one was fixed by the orchestrator after round three (365a1293). It also settled the `--explain` offsets against `studio.h`: all correct, the glm-flash claim was wrong.
  - reviewer (Haiku) rounds 2 and on the hardening: pass with nits; a g++ replica and 300k fuzzed headers.
  - review_fast: hardening rounds 2 and 3 (shop26 ran both; glm-flash once, then refused by quota with deepseek-flash standing in): approve. Corpus tool round 2 (glm-flash approve, shop26 request-changes on a non-ASCII over-length name being classed a crash, a false alarm in the failing direction, not acted on). `vbsp_chop` guard round 2: glm-flash and deepseek-flash approve.
  - The Z.ai 5-hour window ran out mid-afternoon (98% used with five sessions and the coordinator drawing on it); glm legs were refused from then until the 02:00 UTC reset, except where the gate still passed.

---

# Handoff, 2026-11-12 (wave 2 K: VBSP detail props, branch claude/objective-golick-f86a4e)

Cut from master 70a81a33. Not merged, not pushed.

## Done
- #113 5f382927: detail model names of 128+ characters are rejected in IsModelValid (error once per name, props skipped) instead of being written unterminated into the dict lump. Old build: 128-char name unterminated, 172 props on it; new: those 172 dropped, the other 1338 identical.
- #111 57be14e8: cause was not in the -onlyprops path of vbsp.cpp but in material patching. A finished BSP's texdata names VBSP's patch materials (`_wvt_patch`, cubemap patches, chained); the patched->original table lived only in memory and the material system cannot see the BSP pak, so patched faces lost `%detailtype`. `RestoreMaterialPatchTranslationsFromPak` (materialpatch.cpp) rebuilds it from the pak. Old/new -onlyprops props vs the full compile's: WVT test map 759/1479 of 1479, with an env_cubemap 0/1479, d2_coast_01 16692/16708 of 16708 (now exact matches).
- #112 774d196a + 534243fb: -detailclip skips displacements sewn to the candidate's own along a whole edge, as it skips its own. Decision and cost recorded in docs/detailclip.md and on the issue. fightspace3 enriched: displacement removals 3677 -> 50, buried/brush/static prop counts unchanged; flag off byte-identical.
- Review fixes 534243fb, 30f881d8, 17fcc4a7 (docs only).
- New: `game/bin/x64/unit_test/detailprops/detailprop_map.py` (gen a scratch game dir + test VMF with `--longname` / `--overhang`; dump and diff of the dprp lump). Needs the Python `vpk` package for `--longname`, and the SDK path at the top of the file.
- `run_suites.sh` on the final build: all six pass.

## Merge notes
- vbsp.cpp (session G's file): one include (`materialpatch.h`) and one call in the -onlyprops branch. Nothing else.
- Full compiles are byte-identical to the base build on the test maps. d2_coast_01 differs only in ddispinfo_t padding, which also differs between two base runs (#124).

## Filed
- #123: same unterminated-name bug for static props (staticprop.cpp, session J's file).
- #124: ddispinfo_t padding uninitialised, LUMP_DISPINFO differs run to run (matters for #103).

## Open
- review_final (dgx + glm-5.3) not run; it belongs after the merge. shop26 was busy for both fast rounds (deepseek-flash stood in).
- #112 limits documented, not fixed: an edge-sewn cliff wall or overhang is skipped like own relief; a vertex-poor coarse edge can count as sewn over a fine neighbour that diverges between its samples.

## Delegation log
- Implementation by the orchestrator (Opus): small, Windows-toolchain-bound changes verified by real compiles; no implementer delegations.
- reviewer (Haiku) on 70a81a33..774d196a: PASS WITH NITS. Real: the one-vertex sewn rule (fixed in 534243fb), lows on materialpatch (fixed), the static prop twin (#123). Wrong: claimed a 64K-cap abort, but the flag-on set is still a subset of the flag-off set.
- review_fast r1 (glm-flash + deepseek-flash stand-in, shop26 lane_busy): one high was wrong (it said the game lump is 32; bspfile.h has 35). Lows acted on in 30f881d8.
- review_fast r2 on 774d196a..30f881d8 (glm-flash + deepseek-flash, shop26 lane_busy): both approve; one low documented in 17fcc4a7.

---

# Handoff, 2026-11-12 (wave 2G: VBSP block pass, branch claude/wave2-vbsp-block-2b5d08)

Not merged, not pushed. Cut from master 70a81a33.

## Done
- Step 0: VBSP output was already reproducible on this tree. 5 of 5 repeat compiles were identical in every lump on fightspace3_unittest and on d1_trainstation_03 (sky map, HDR default cubemaps in the pak lump). The wave 1 scratch BSP diff is now `game/bin/x64/scripts/bsp_lumps.py diff`, and `bsp_lumps.py repro` drives it: interleaved variants, BSP and `.prt` compared with the first compile (18dbb770, hardened in d9b06b3f, 86feb1da, e1ad59b7).
- 8da6a1fb (refs #106): the dispinfo lump's two padding bytes per entry (offsets 38-39) were heap garbage, and gm_fightspace_redux differed there run to run. Now zeroed. This is the only output difference from the pre-wave-2 binary on every map checked.
- #103 33e79441 + d9b06b3f: the block pass runs on `-threads` threads with identical output. The default is one thread per CPU, at most 8; `-threads 0` means the default. A serial PrepareBlockPass creates every plane the threads look up, in the old serial order, and makes the shared areaportal-in-water fixup writes. The threads run with planes frozen (CreateNewFloatPlane Errors). Clip-plane numbers are thread_local; node and brush id counters are atomic. Evidence: 105 threaded and serial compiles across 4 maps, all identical (counts in the commit). The speedup is real but small: the block pass is 1-5% of VBSP time (fightspace_redux 0.46 -> 0.18 s of a 15 s compile).
- #105: measured. A brush-count adaptive grid (`-adaptiveblocks N`) wins indoors (trainstation_03 -12% PVS triangles) and loses 18-63% on d2_coast_03, so it is rejected as a default. Tables are on #105. The code lives only on branch `claude/wave2-105-adaptive-experiment` (8f98de84), **do not merge it**. Closed by this handoff commit.
- Filed #119 (question): `-blocksize 2048` beats stock on all three maps measured (-2.5% to -4.7% triangles, vis 4x faster on the open maps), but exact vvis on trainstation_03 gets 2-4x slower. The default change is the user's call.
- `run_suites.sh` on this build: all six pass (bspwalk selftest 175, fixtures, lmoptimizer 100, proplm 3, vvis_sightline 2/2, vvis_mergeflow 2/2).

## Decisions nobody has confirmed
- In pass 0 every block now sees every block's areaportal-in-water fixup; before, a block saw only those of earlier blocks. This only matters for an areaportal in water that spans blocks. No map checked hit it (canals_07 has both and is unchanged).
- The default thread cap is 8. The basis is a noisy sweep on this box: 4-8 threads best, 16-32 slower.
- #105 is closed as "not worth it" for the density criterion. An occlusion-aware criterion was not tried.

## Merge notes for the coordinator
- Commits: 18dbb770, 8da6a1fb, 33e79441, d9b06b3f, 86feb1da, e1ad59b7, and this handoff. Do not merge `claude/wave2-105-adaptive-experiment`.
- Touches `vbsp.cpp`, `csg.cpp`/`csg.h`, `brushbsp.cpp` (BoundsPlanes split out of BrushFromBounds; atomic ids; a stats reset gated), `map.cpp` (g_bPlanesFrozen), `vbsp.h`, `disp_vbsp.cpp`. Session H edits `brushbsp.cpp` and `portals.cpp` later; my brushbsp.cpp changes are near lines 200-230, 310-360 and 1460. `portals.cpp` is untouched.
- vbsp's log now prints `Block pass: X s (of which serial prepass Y s), N threads`.
- After merge, rebuild vbsp; `bsp_lumps.py repro` is the identity check.

## Not verified
- No in-game check (output matches the old binary except the zeroed padding, so none is needed for #103).
- No timing on shop26; dev-box wall clock only, with base-versus-base noise stated in the commit.

## Delegation log
- Implementation (#103, the padding fix, the #105 experiment, tools) by the orchestrator (Opus): tightly scoped serial work in files I was reading; the container cannot build MSVC. No implementer delegations.
- reviewer (Haiku) on 70a81a33..33e79441: PASS WITH NITS. Acted on: duplicated brush predicate, `-threads 0`, header/version blind spots in `bsp_lumps.py diff`, `.prt` not compared, `bsp_lumps.py repro` path handling. Not acted on: the atomic ids vary run to run (not in output).
- review_fast round 1 (extract, same range): glm-flash approve. Its lows: game-lump flags/version (fixed) and timer wording (fixed). shop26 timed out at 2700 s with no findings; its partial raised one lead, whether other RunThreadsOn callers change with the thread default. Checked: the block pass is the only one in vbsp and the common files it links.
- Round 2 on d9b06b3f (shop26 busy, deepseek-flash stood in): glm-flash approve, deepseek comment. Both flagged, by running synthetic BSPs, that `bsp_lumps.py diff` keyed game lumps by id, so order changes and duplicates were invisible. Fixed in 86feb1da.
- Round 3 on 86feb1da: glm-flash approve, deepseek request-changes (2 medium: bytes in lump 35 outside the entries not compared; OSError exits 1). I adjudicated after round three and fixed both in e1ad59b7, verified by running (real lump 35 has no uncovered bytes, so nothing was hidden in practice). e1ad59b7 is tools-only and was not reviewed again.
- review_final (dgx + glm-5.3) not run: it belongs after merge, per CLAUDE.md.

---

# Handoff, 2026-11-12 (wave 2 H: precision, #110 and #104)

Branch `claude/wave2-precision-5371cf`, cut from 70a81a33. Not merged, not pushed. Commits: 4fcfb7cf, 2bfe6f88, c0c762fa, 03b85c6e, 02ce87a4 (code), then three with this file and review follow-ups.

## Done
- **#110, cleanup (4fcfb7cf), no PVS change.** `g_pMergePortals` is gone (mergeflow builds from `portals[2i].winding`); MPI, MySQL and the empty `WaterDist.cpp` are out of `vvis_dll.vpc`; dead declarations, counters and uncalled functions removed; usage text fixed; an option missing its value says so (it used to read past `argv`). PVS byte-identical to 70a81a33 on cm_laststand, d1_trainstation_02_hrcs, ddd_market, validation, validation_harder (default flow; `-threads 1` on the four other than d1; `-mergeflow` against master's `-mergeflow` on all five).
- **#110, stack (4fcfb7cf).** The flow's reserve is derived from `sizeof(pstack_t)` (62 MB), a waiting thread only helps with half of it left, and a chain deeper than its thread holds stops with an Error. Checked with a synthetic corridor and `-trace`: 5,000 deep completes, 8,000 stops at 7,011 with a message, master exits 139. One level is 9,341 bytes. Real maps: deepest chain 7 to 48 portals, under 1 MB (`vvis -v` prints it; the number varies by a portal between runs).
- **#110, portal planes (2bfe6f88).** Not what the issue asked. It asked to reject a portal whose plane comes out zero as corrupt input. Three portals in eleven real maps are like that (first two points equal, or first three on a line) and have real area, one of them 930 by 300 units; vvis, and Valve's SDK vvis, closed them both ways. They now take the plane of the whole polygon. d3_c17_02_camera gains 2 cluster pairs, l4d_smalltown01_caves 43, none lost; the five maps above are unchanged. New fixture `smalltown_repeated_point` in `vvis_sightline` (fails before the change, passes after). `mergeflow.cpp` copies plane and sphere from `LoadPortals`; prtvis's double build has the same rule.
- **#110, sort tie-break (03b85c6e).** Equal might-see counts go in file order. Four maps identical, ddd_market gains one cluster pair (155<->1235 of 271,880) and loses none. `-threads 1` equals the default on four maps. Ties are common (ddd_market: 4,498 of the 7,424 portals vvis flows, which is its 3,712 file portals taken both ways).
- **#110, the rest.** #89's text corrected on GitHub. `-mpi...` options warn and are ignored again, `-threads -1` is accepted again (02ce87a4, from review).
- **#104 (c0c762fa, 02ce87a4): measured, not built.** `docs/vbsp_sliver_measurements.md`. Slivers come from the brush planes, not from float winding arithmetic: no leaf has an empty cell in double on any of eleven maps; a double rebuild of every map's portals has the same cluster pairs, slightly more thin portals, and more short edges when its clip is exact (with VBSP's 0.001 tolerance: fewer on two of the five maps compared, more on two); its PVS is the `.prt`'s with the plane bug fixed, give or take what starting a winding at another corner moves (0, 0, 1, 35 pairs against controls of 1, 1 to 5, 1 to 3, 29). Tools: `experiments/prtvis/sliver_stats.py`, `double_portals.py`, `prt_variants.py`, `.agents/scripts/vvis_pvs_compare.py`, `make_corridor_prt.py`.
- `run_suites.sh`: all six pass on the build at 03b85c6e; `vvis_sightline` and `vvis_mergeflow` again at 02ce87a4.

## Not done
- Float against double timing of the vvis flow. shop26 has no `gameinfo.txt` on either drive, so nothing was run there. Filed as #121.
- `run_compare_tests.ps1 -Tool vvis` was not run on this branch (the coordinator's run on master passed `basic` and `harder` and did not get through the production maps). One data point for its open question: the SDK's float `vvis.exe` and this tree's double flow, before the plane fix, write the same cluster PVS on d3_c17_02_camera (871 clusters) and l4d_smalltown01_caves (890), no pair on either side only.
- Nothing was looked at in game.
- Which two tied portals swap for ddd_market's new pair was not traced.
- The help gate in `WaitPortalDone` never engaged in any run, even with the reserve cut to 1.5 MB in a scratch build.

## Decisions nobody has confirmed
- Portals with a zero first-three cross product are opened, not rejected. Default PVS changes (gains only) on maps that have one.
- The tie-break changes ddd_market's PVS by one pair.
- #104 is closed by a "do not build it" result. `Closes #104` is in c0c762fa.
- Follow-ups filed: #120 (VBSP `SplitNodePortals` keeps an unclipped winding when one split side is tiny, drops the portal unfreed when both are, and never prints the tiny count), #121 (the timing), #122 (question for the user: cull portals under about 1 unit wide? they carry up to 1.6% of visible pairs).

## Merge notes
- No overlap with session G: no file under `src/utils/vbsp` is touched. The wave plan below expected H to edit `brushbsp.cpp` for #104 and so said to merge G first; with #104 measured and not built, that ordering no longer binds H. `AGENTS.md` gets two lines in its Scripts list.
- `vvis_dll.vpc` changed and `WaterDist.cpp` is deleted: run `createallprojects.bat` after merging, or the pre-build step fails.
- Erratum: 2bfe6f88's message says the eleven maps have 37,499 portals. They have 39,499.
- Default output changes in two ways, gains only on the maps tested: the PVS of any map with a first-three-collinear portal (`sliver_stats.py <map.prt>` prints the count as `first3_on_line`), and, from the sort tie-break, possibly a pair or so on any map (of five, only ddd_market moved, by one pair, and it has no such portal). Compare before and after with `.agents/scripts/vvis_pvs_compare.py`.

## Environment notes
- The pristine BSP+PRT pairs used for PVS comparisons live in session scratchpads and will be cleaned up: five in `%TEMP%\claude\796c264bc82f8b5e\...\scratchpad\maps`, ten in `%TEMP%\claude\16ad1aec95a8045d\...\scratchpad\maps`. To rebuild a set: compile the VMF with `vbsp_lmo -game <dir>` and keep the `.bsp` and `.prt` before vvis touches them.
- gm_fightspace_redux without func_viscluster: `experiments/prtvis/vmf_viscluster.py strip`, then vbsp with `-game hl2mp` gives 3,737 clusters and 9,580 portals in 14 s; `vvis_optix -mergeflow` takes about a minute.
- Piping a build script through `Select-Object -First N` ends the script when N lines are out, before its later steps run (a copy step was skipped that way).
- A static claim from review that was run and is not so: `#pragma fp_contract(off)` does not outlive `#pragma float_control(pop)` under `/fp:fast` (a probe contracts again after the pop with `/arch:AVX2`), and the vvis project builds without `/arch` anyway.

## Delegation log
- scout (Haiku): map of VBSP's portal and winding code for #104, one attempt, accurate (the two claims that went into docs were re-read in the source).
- Implementation by the orchestrator (Fable), no `implement_single` or `impl`: every change needed the MSVC build and repeated vvis runs on local maps to check, and the measurement scripts were written against results as they came in.
- reviewer (Haiku) on 70a81a33..03b85c6e: pass with nits, no code defect; one valid medium (the write-up's control was confounded), fixed in 02ce87a4.
- review_fast on the vvis range: glm-flash, and deepseek-flash standing in for shop26 (lane_busy). Lows only: the stack comment (both, and Haiku), `-threads -1`, a comment. All fixed in 02ce87a4.
- review_fast on the tooling: glm-flash only (shop26 busy, the stand-in refused as session_busy). Two mediums on the write-up (the control again, and the intro), five script lows. All fixed in 02ce87a4.
- From the coordinator's final review of the wave 1 VVIS range (GLM-5.3 and dgx): `-mpi` hard failure (confirmed by a run, fixed); dead VMPI entries and the missing depth check (already done here); `fp_contract` (run, not so); two-sided sight-line fixtures (not done: over-inclusion is covered by the mergeflow test and the reference comparison).
- Round 2 on 02ce87a4: shop26 (qwen3.8-27b) and glm-flash, both ran. No code finding. One finding on the write-up from both (a range in the conclusion with no table behind it), fixed in the commit that adds this section. Not acted on: `vvis -mpi 4` with no map takes "4" as the map (it failed before as well, with a clearer message), and an `-mpi_...` value that itself starts with `-` is still an unknown option.
- Round 3 on 1637d84d (docs only): glm-flash, and deepseek-flash standing in for shop26 (lane_busy). Two mediums and five lows, all wording in this section and in the write-up (the merge note left out the tie-break; one sentence inferred a double build's output from the exact rebuild's areas; the 7,424 portal count is directed portals). Fixed in the commit after 1637d84d and not sent round again: after round three the orchestrator adjudicates.
- review_final on 70a81a33..02ce87a4: the glm-5.3 leg was refused by the quota gate (5-hour window at 92%) and not forced; Kimi stood in ($0.90): request-changes, one medium and one low. Medium, reproduced on a real map with one portal removed: `double_portals.py --write` silently left out a rebuilt portal that had no `.prt` portal to pair with. Fixed (such portals are appended and counted). The four files the PVS runs used come out byte-identical from the fixed script, so no measurement changes. Low: the plane fallback also runs when the cross product is too small to have a length, which no portal file can produce; kept, and the comment now says so. The dgx leg was still running after 50 minutes when this was written; its findings, if any, go to the coordinator.

---

# Handoff, 2026-11-12 (wave 2J: prop lightmaps under #54, branch claude/wave2-proplm-84e225)

Cut from master 70a81a33. Not merged, not pushed. Design notes for everything below are in `docs/proplm.md`.

## Done (on the branch)
- #56 a28b1a75, fixes 81401319 and e587626e: one exact UV overlap detector (`src/utils/common/uvoverlap.cpp/.h`) for both VBSP and VRAD. Rules: cell centres, an exact tie rule, and fold/repeat/other categories. It lives in utils/common because that is the only tree both tools compile; it reads no files. `vrad -uvoverlap <model|.uvmesh> [-uvoverlapres N]` prints the report. Test written first: `test_proplm_uvoverlap.py`, with hand-drawn fixtures and an exact Python reference; the old detectors failed it, e.g. mirrored 0% where 100% is right. e587626e restores the rebake's pre-#56 decisions: self-overlap is extra claims over the island's unfolded cells, and the skip rule (`movableCells == 0`) was checked equal to the old one.
- #61 09f0fa7b: proplm props are in VRAD's tracer, so they cast and receive shadows. They honour modelscale, disableshadows, disableselfshadowing (and -nossprops) and ignorenormals. Trace id: TRACE_ID_STATICPROP | (0x800000 + job). Test in `test_proplm_vrad.py`: before the fix a blocker cube left the lit faces at 578.1; after, they darken below 0.7x.
- #69 4c54d688 (+$tooltexture in a1a97e75): any other `$` key that names an existing VTF fails the material with a per-prop Warning. Checked with $basetexture2 in a scratch game dir: the fridge keeps its model, gear01 still rebakes.
- #68 113bb421: byte-identical rebaked VTFs are shared, found by CRC and length, then a full compare. On stock content no two distinct models share: gear01 and gear02 use different layouts. A renamed copy of gear01 cuts the pak lump from 1,445,419 to 1,095,551 bytes.
- #67 7385beb2: lower LODs are kept. The corners of a spanning lower-LOD triangle get vertex copies, and the VVD (with fixups), the MDL counts and offsets and both VTX files are rewritten and read back. fridge keeps 1 lower LOD (before, LOD 1+ were off); gear01, gear02, wallpile002a and laundry_dryer001 keep 4. The rebake pak grows from 2,814,848 to 2,823,958 bytes. This also fixes an existing heap corruption: a material that failed part-way freed uninitialised VMT handles (combine_monitorbay).
- #64 280f8079 (Refs only; the issue stays open for the in-game checks noted on it): the five Lua leads were each confirmed under a LuaJIT mock, then fixed.
- Filed from session C's leads, both confirmed: #117 (hull vertices read without VVD fixups: 174 stock $staticprop models get wrong per-mesh hulls), #118 (ComputeConvexHull stackalloc is unbounded). From reviews: #126 (texels used only by kept lower LODs stay unlit, 0-6% of their samples), #127 (lower-LOD decisions read only the dx90 VTX).
- `.agents/scripts/proplm_rebake_ab.py`: compiles the staticpropbounce fixture with rebake props; A/B of two VBSP builds, pak diff.
- Suites on e587626e: all six pass (proplm 6 passed). Re-run after a1a97e75: proplm passes, and the 4-model A/B pak is unchanged.

## Not done / not verified
- Nothing was looked at in game: shadows from proplm props, kept lower LODs, the Lua fixes (#64 lists the checks), and shared VTFs.
- #67's fixup path is covered by one model (laundry_dryer001). Multi-bodypart static props with lower LODs: none were mounted to test.
- Baked lighting is GPU and not bit-deterministic; the #61 test uses ratios.

## Decisions nobody has confirmed
- uvoverlap lives in utils/common. Overlap percentages are now distinct cells, so the logged figures changed (fridge 36.9%, gear01 65.5%, gear02 31.6%); the decisions did not.
- #69 refuses unknown texture keys by default instead of leaving them as they are.
- modelscale is applied to the proplm bake. proplm shadows are always triangles (no -StaticPropPolys gating).
- proplm trace id base is 0x800000. Hit consumers only test the TRACE_ID_STATICPROP flag.
- Under -fast the per-entity proplm warnings now print, because the shadow triangles are added under -fast too.
- #64's draw-failure latch keeps a prop stock until proplm_reload, even after a transient failure.

## Merge notes
- Files: src/utils/common/uvoverlap.*, the vbsp/vrad .vpc files (re-run createallprojects after merging), src/utils/vbsp/proplm_rebake.cpp, src/utils/vrad/vradproplm.*, vradstaticprops.cpp, vrad.cpp (two small hunks: -uvoverlap and the PropLm_AddPolysForRayTrace call), game/addons/proplm/lua, game/bin/x64/unit_test/proplm, docs/proplm.md, .gitignore (uvmesh fixtures), AGENTS.md (one script line).
- Not touched: bsplib.cpp, vbsp.cpp, brushbsp.cpp, map.cpp, vvis, bspwalk.
- Untracked A/B binaries in game/bin/x64 (vbsp_base.exe, vbsp_69.exe, vbsp_68.exe) are scratch; delete them.

## Reviews
- #56: Haiku reviewer (FAIL on the gate metric, now fixed) and review_fast (shop26 + glm-flash; same gate finding plus lows); fixes in 81401319 and e587626e.
- Round 1, #61/#69/#68/#64 and the uvoverlap fixes: glm-flash only, shop26 timed out. Four lows; three fixed in a1a97e75, one accepted (-fast warnings).
- Round 2, #67 and the gate: glm-flash and deepseek-flash approve (shop26 lane_busy); one pre-existing low filed as #127. Haiku reviewer: PASS with nits, its main point filed as #126.
- Round 3, on a1a97e75: shop26 and glm-flash both approve, no findings. This is the final code sha.

## Delegation log
- #64: `impl` (Sonnet). All five leads confirmed and fixed under a mock; first try.
- #67: `impl-opus`, started there as a hard class (VVD/VTX/MDL rewrite). Succeeded first try; it also found and fixed the heap corruption.
- #56 review: `reviewer` (Haiku). Caught the gate decision change, which both third-party lanes also flagged.
- #67 review: `reviewer` (Haiku). PASS with nits; it tested 4 new models.
- Not delegated: #56, #61, #68 and #69 implementation (orchestrator; small and tightly coupled to code already read), and the session C lead checks (scratch scripts over the VPKs).
- Third-party: review_fast x4 (one #56 group, rounds 1-3). shop26 timed out once and was busy once; deepseek-flash stood in once.

---

# Handoff, 2026-11-12 (wave 2 session I: bspwalk queue, branch claude/wave2-bspwalk-dec8c4)

Cut from master 70a81a33. Not merged, not pushed. One commit per issue; `Closes` where done, `Refs` plus an issue comment where not.

## Done
- #47 9d28a485: launcher and trigger-target arcs in pair order, not thread order (deterministic arc lists).
- #44 1e5e4d9b: the GPU visibility selftest checks count as GPU-only. #48 354acaa0: the fixture harness refuses two fixtures with one number. #41 62c61acf: `-arccheck`'s discarded GPU-only flood makes no surf-flight eyes.
- #114 77df85c3: the GPU sweep kernel lists clear pairs and the one-way occluder re-check runs on the CPU in parallel; same tiers and hidden set. No speedup figure is claimed: on this shared box the same d1b face pass ran 9 s to 254 s run to run.
- #43 eb83fa33: load-time rejection of malformed node, brush, leaf, leaf-brush and texdata indices. #115 items 4, 6 c33e8b99: a node graph that is not a tree (or deeper than 4096) is refused; `narrow_*` are null under `-exploits`.
- #37 6656c632: `LumpFits` before every fixed-array `CopyLump` in bsplib (a lump longer than its array is refused instead of overrunning). 4f758ebe: every lump read and every game sub-lump is bounded by the file size, the game-lump dictionary is checked (coordinator lead; master segfaulted on all three corrupt cases).
- #36 ac685a68: why `memoverride.cpp` must stay in bspwalk (reproduced the RtlFreeHeap fault without it), vrad disp radial leak fixed.
- #85 526a724e: `-traceface` replays a GPU verdict on the CPU to name the eye; `seen_from` in the JSON. Mirror pass added in 38a713eb (f17 faces 1 and 8 named).
- #115 item 9 d1ae921c: `bspwalk_runner.py` / `lmoptimizer.py --vphysics` pass `-vphysics` through. Item 1 156ede15: a seam filler whose thick region is empty tries the thin pass (selftest TestSeamSloped, 177 checks).
- Review round 1 fixes 38a713eb: sweep pairs checked in 2^18 windows, shared helper-thread budget in `DirFreeGroups`, `LumpFits` for overlay fades, `LUMP_MAP_FLAGS` bounded (corrupt case `map_flags`: master segfaults, now refused).
- #50 (partial) 1534bffc: mirrors set up lazily under `call_once` when the face pass first reads one. fightspace3 with vis data: vis 240 s -> 116 s, same verdicts.
- dcbacc97 (final review fixes): `s_FaceCapped` atomic; bsplib's legacy ambient-light lumps bounded (Refs #37, #50).
- #34 closed by measurement (coordinator closed it): the face pass is 0.003 s of a 240 s vis stage on vis'd fightspace3; no code change.
- 98a30b81 (final review fix, Refs #43): a map whose leaves name clusters past the vis lump's count is no longer refused; it warns and is walked as one without vis data (no tier A, only more visible). A cluster below -1 is still refused.

## Not done
- #39: options posted for the user (sample budget; the memory guard makes the sample count nondeterministic). Needs a decision.
- #115 items 2, 3, 5, 7, 8: listed on the issue.
- #77: the eye at (-2704,-3400,768) is on rooftop node 14389, reached by a prop arc + slide chain; the vis is right given that reach. Needs a reach decision. Comment posted.
- #38: fall-column flood measured (de_dust: tier A 19, B 321; fightspace3 80.9 s for 1.49M of 1.57M nodes). Comment posted, not implemented.
- #50 remainder: the mirror cull over large vis clusters (the 73 s now inside the face pass on fightspace3) still wants the 512u cube split the issue proposes.

## Decisions nobody has confirmed
- `memoverride.cpp` stays in bspwalk (#36).
- Seam fillers fall through to the thin pass when the thick region is empty, but an empty inset region still ends the pair (safe direction: fewer fillers).
- A leaf/vis cluster disagreement drops the vis data for the whole map rather than refusing it or trusting the PVS for the other leaves.
- Node trees deeper than 4096 are refused (a guess; no installed map comes near).
- The loader now refuses BSPs whose lumps or game sub-lumps lie outside the file. A scan of 2,641 installed BSPs: 7 v19/v20 maps rejected (6 Arctic Adventure, ep1_citadel_00_demo); master already refused ep1_citadel_00_demo and the one Arctic Adventure map run. 1,569 non-LZMA v19/v20 maps (the 38a713eb and 98a30b81 messages say 1,992: that total wrongly included 423 LZMA maps that were never checked): no flags lump over 4 bytes, one map (ep1_citadel_00_demo) with leaf clusters past its vis lump, and none of the 141 on bsplib's legacy ambient path has a short or out-of-file ambient lump.
- With lazy mirrors, `capped_faces` counts only mirrors that were set up (fightspace3 900 -> 110).

## Verification
- `run_suites.sh` all six pass on dcbacc97 (selftest 177, fixtures, lmoptimizer 100, proplm 3, vvis_sightline 2, vvis_mergeflow 2).
- Same tier A/B counts and hidden sets on d1_trainstation_02_hrcs (A 100, B 274), d1b (A 100, B 171) and fightspace3 vis'd and unvis'd, after every performance change.
- Not verified: wall-clock speedups are single runs on a shared box (session G owns timing); nothing was run on shop26.

## Merge notes
- Master has moved (K, G, H, J merged) but nothing on master touches `src/utils/bspwalk`, and `bsplib.cpp`, `lmoptimizer.py`, `bspwalk_runner.py` are unchanged on master since 70a81a33 (coordinator), so this should merge cleanly. bsplib changes affect every tool: rebuild the whole solution.

## Delegation log
- All implementation by the orchestrator (Opus): every change needed the MSVC/OptiX build and GPU runs inside the loop, so no `implement_single` or `impl`.
- `reviewer` (Haiku) on the first commits: pass with seven nits, all addressed in 38a713eb or noted above.
- `review_fast` round 1 (70a81a33..4f758ebe extract): glm-flash request-changes (overlay fades and map flags guards, sweep memory, thread fan-out), deepseek-flash stand-in (shop26 lane busy) agreeing plus the mirror seen_from gap; all fixed in 38a713eb.
- `review_fast` round 2 (4f758ebe..1534bffc): shop26 approve (ran a g++ model of the windowed OR and the budget), glm-flash approve (ran models of both); one low and three notes, fixed in 51a872c6 (comments and usage only).
- `review_final` (70a81a33..51a872c6 extract): glm-5.3 comment, dgx request-changes, kimi (the hedge, dgx past 50 min) request-changes. Adjudicated by the orchestrator (round 3):
  - Leaf-cluster gate refusing a map the face-cluster path tolerates (glm-5.3 and dgx, medium): fixed in 98a30b81 (drop the vis data instead); its own glm-flash `review_single`: approve.
  - `s_FaceCapped` byte-write race from lazy mirrors (kimi medium, glm-5.3 low, shop26 and glm-flash notes in round 2): made atomic in dcbacc97 (glm-flash `review_single`: approve, no findings).
  - Legacy ambient-light lumps not bounded (kimi medium): `LumpInFile` plus a length check against the leaf count, dcbacc97.
  - Refuted: DirFreeGroups' budget from a -1 thread sentinel (dgx low): `ThreadSetDefault` replaces -1 with the processor count before the face pass.
  - Accepted, not changed: the first large re-check takes the whole helper budget (dgx low, performance only); `dirGroups`, `segs` and `blocked` keep their peak capacity (dgx note, bounded by the 2^18 window); the listing sweep kernel no longer stops at the first clear pair (dgx note, by design: the list is needed for the one-way re-check); traced faces made visible by a capped GPU sweep get no `seen_from` (kimi medium, diagnostic only: noted on #85).

---

# Handoff, 2026-11-12 (wave 1 merged into master, wave 2 started)

The batching campaign: open issues grouped into waves of parallel worktree sessions (plan in the "Open issues batch grouping" session, 2026-11-10). Wave 1 ran 2026-11-11 as sessions A-F; its coordinator stalled before merging anything. This session merged it and started wave 2.

## Done
- Wave 1 is on master. Merge commits: A a172c307 (VBSP fixes), C 6fc25379 (static props), B 3038abd7 (VVIS), E ef19476b (Python tooling), D d4ee0865 (bspwalk). Tag `pre-wave1-merge` is the master before them (e12e52aa). The only conflict was this file; every section is kept below. F (#90) was diagnosis only, posted on the issue.
- Pushed to origin on 2026-11-12 at 70a81a33 (the user's call). That closed the 28 wave 1 issues with `Closes` lines. #77 was closed too, by an older commit (3e9035fd), and was reopened: its remainder is in session I's queue. #38 and #90 stay open as intended.
- Rebuilt in the main checkout after the merge (`createallprojects.bat`, then `buildallprojects.bat`): 0 errors. The binaries in `game/bin/x64` are from merged master.
- Suites on merged master, all pass: bspwalk selftest 175 checks; bspwalk fixtures 29 of 29 with `-vischeck` (must_visible 309 of 309, must_hidden 205 of 205); lmoptimizer 100 passed (the two real-compile tests ran); proplm 3 passed; vvis_sightline 2 of 2; vvis_mergeflow 2 of 2.
- New: `.agents/scripts/run_suites.sh` (those six suites, one line each) and `.agents/scripts/review_extract.sh` (small extract repo for third-party reviews; the full 711 MB snapshot does not launch).

## Final review of wave 1 (review_final on the merged ranges, from extract repos)
Every finding was static reasoning unless it says "ran". D had its own final review on its branch.

Python tooling (E, plus D's runner changes): dgx and glm-5.3, 8 lows.
- Fixed: `vbsp_chop` recursed once per cut and raised RecursionError past about 31k luxels, which dropped the transfer-growth warning (reproduced; ba80f5c0, guard added in 300b72d0). `vis_simulator.py` had no `--max-lightmap-dim` (b8b2efc5).
- Void: "fog faces are counted but VRAD makes no patch for them". `STATIC_FOG` is defined nowhere, so VRAD does make them.
- Kept as known approximations: the rectangle fast path over-counts a sheared face by about 0.3% (glm-5.3 ran a differential); displacement patches are modelled as a box tree.
- Not acted on: vmt_checker's new search path set differs from the old lookup in the direction of what the engine does.

VVIS (B): dgx and glm-5.3, lows only. Sent to session H for #110: dead VMPI entries in `vvis_dll.vpc`; `-mpi` is now an unknown-option failure where `-cuda` kept a warn-and-ignore branch; `fp_contract(off)` is not restored after the pop in `vvis.cpp`; no recursion depth check (about 1,450 levels per DFS at worst nesting). Checked clean by both: the fp pinning, thread independence by reading, `-trace`.

VBSP (A + C): dgx, glm-5.3, and Kimi as the overtime stand-in ($1.07). 15 findings.
- Real, all three agree: the `-forcedynamicpropsasstatic` fallback rotates vertex and tangent data in a VVD buffer nobody validated (it is not the file #70's vertex check loads), so a corrupt VVD writes out of bounds. Being fixed with three smaller items (MDL magic read before a size check, unclamped bone count in the SMD writer, a temp file left on the failure path).
- Being measured, not yet decided: dgx's claim that #70's validators are stricter than the formats, so real props could be dropped. A corpus tool that feeds every mounted model through VBSP is being written to answer it.
- Sent to session I with #37: `ParseGameLump` copies from unvalidated sub-lump offsets (stock behaviour; #63's cannot-inflate branch clamps with a wrong bound).
- Void: the keyvalue-check gap. `KeyValueText()` is guarded on `keyvaluesize`.
- Filed: #125, the SMD writer reads a mesh's material as a texture index while the shared walker calls it a skinref index.
- Not acted on: a heap vector per leaf test in the static prop leaf walk (unmeasured); `-threads` warning on every compile (session G is making the option real); `-tmpout` no longer redirects glview output (intended by #95).

## In progress when this was written
- Two implementers in their own worktrees: the VBSP hardening fixes above, and `prop_corpus_check.py`.
- `review_fast` round 2 on 300b72d0.
- `run_compare_tests.ps1 -Tool vvis -All -SkipVisualCheck`, the first run of the three-way harness since #89 made the flow double, was stopped by hand after 84 minutes because it held every core on the box session G times on. What it showed: `basic` and `harder` pass, with `vvis_optix -threads 1` byte-identical both to the SDK's `vvis.exe` and to the default thread count (so on those two maps double changed nothing). `trainstation_02` (d1_trainstation_02_hrcs) could not start: its VMF is not in `bsp_unit_tests`. `fightspace3` (fightspace3_unittest) never left phase 1: the SDK reference `vvis.exe` was still running at 84 minutes. `visibility` was not reached. Whether the reference comparison still holds within tolerance on a production map is therefore still unanswered; run those two tests on a quiet box.
- Wave 2 sessions, each in its own worktree cut from d4ee0865 or later, none allowed to merge or push:
  - G, VBSP block pass: #103, #105. Owns wall-clock timing on the dev box.
  - H, precision: #110, then #104.
  - I, bspwalk: #47, #114, #39, #41, #44, #43, #37, #36, #48, #85, #115, #77, #38, then #34, #50.
  - J, prop lightmaps under #54: #56, #61, #67, #68, #69, #64.
  - K, VBSP detail props: #113, #111, #112 (proposed by the coordinator, started by the user).

## Next
1. Take the two implementers' branches: check the VBSP hardening against its crafted-input runs, read the corpus result and decide dgx's validator claim, rebuild the main checkout, rerun the suites, gate the fix commits.
2. Merge wave 2 as its sessions finish (G and H both edit `brushbsp.cpp`; merge G first).
3. Not batched: #99, #98, #97 (research, after #103); #101; #102; #100 (user decision); #90 (C++ fallback not implemented); #15 last.
4. The six wave 1 worktrees and branches are merged and can be removed (`wave1-bspwalk-b` holds only line-ending diffs on expectation files).

## Decisions made in wave 1 that nobody has confirmed
- #89 was fixed by moving the whole portal flow to double, so the default PVS is no longer bit-identical to Valve's float vvis.
- The MPI path is deleted (#51).
- bspwalk's default is intended movement; the 1.25 x air-speed factor is the session's judgment (`intended_air_speed` in the profile).
- #94's fix is opt-in (`-hintprotect`) because it measured no better.

## Delegation log
- Merge, build and suites by the orchestrator (Fable).
- review_final x3 on extracts: all six base legs ran to a verdict (glm-5.3 in 16 to 26 min, dgx in 54 to 79 min). The Kimi overtime hedge fired on the VBSP group only; the other two were skipped (one paid reviewer at a time per session) or not needed. Kimi rated two items high that the others rated medium or low; none of the three ran anything on the C++ extracts, so every C++ finding had to be confirmed by reading here. dgx was the only one to notice that #70 validates a different VVD file than the fallback rotates.
- Python fixes by the orchestrator (three small commits; tightly scoped, no delegation).
- reviewer (Haiku) on ba80f5c0..b8b2efc5: pass with nits. It ran old-versus-new differentials and found the one real problem, a hang on a no-progress split, with a reproducer. Its nit (the 2 to 125 check is repeated in two front ends) is not acted on: `lmoptimizer.py` is session I's this wave.
- review_fast on the same range: shop26 `lane_busy`, deepseek-flash stood in. glm-flash and deepseek-flash both approved and both raised the same hang plus a test that did not pin order. Fixed in 300b72d0. Round 2 on 300b72d0: launched, glm-flash only so far.
- impl (Sonnet) x2, isolated worktrees: VBSP hardening from the review; `prop_corpus_check.py`. Launched, results pending.

---

# Handoff, 2026-11-11 (wave 1A: VBSP small fixes, branch claude/wave1-vbsp-fixes-4262d5)

## Done (on the branch, not merged, not pushed)
- #106 47723de1: detail and static prop lump entries are zeroed before filling. Before: two runs of one exe on fightspace3_unittest differed in 67 dprp and 152 sprp bytes. After: every lump identical.
- 060c85c1 (refs #106): the default HDR cubemap's spheremap face is zeroed after GenerateSpheremap (prebuilt vtf.lib leaves uninitialised texels). Old build: 7 of 20 runs of a sky map put 355 or 1408 garbage bytes in cubemapdefault.hdr.vtf (pak lump). New: 0 of 20. With both fixes VBSP output is lump-for-lump reproducible, which #103 depends on.
- #93 157d009f: GetVisCluster keeps the largest-overlap func_viscluster (was the lowest-indexed one over 10%). Changes the .prt of maps where a leaf is covered >10% by two visclusters. Checked on a hint-cut test room: the cluster portal moved from x=696 to x=304 as predicted.
- #95 685c401b + 6efdea39: value options are bounds-checked (and never take the map file), usage text matches the parser, -dumpstaticprops accepted, -threads and -tmpout warn and are ignored, dead subdivide code deleted.
- #94 d788739e: confirmed (TestBrushToPlanenum clears *hintsplit on entry, so the gate saw only the last brush). The OR-fix is opt-in as `-hintprotect` because it measured no better: trainstation_03 and gm_fightspace_redux byte-identical, trainstation_05 neutral, d2_prison_01 +18 clusters, +5.6% faces, +0.7% expected triangles and 9 new FindPortalSide warnings. Default output unchanged.
- #107 5bb10d09 (impl, Sonnet): -detailclip tests candidates against displaced triangles (from mapdispinfo, so -onlyprops works), skipping the candidate's own displacement. Flag off: identical. Flag on: subset of the old output. The old "displacement brushes excluded" note in the #92 section below is now only a guard (the loader already drops displacement parent brushes).

## Follow-ups filed
- #111 -onlyprops places ~half the auto detail candidates of a full compile (pre-existing).
- #112 -detailclip seam false positives against sewn neighbour displacements.
- #113 detail model names of 128+ chars are written unterminated into the dict lump.
- Not filed (outside VBSP): vrad's usage text describes vbsp's -threads (vrad.cpp ~3514); Stripify in src/utils/common/mstristrip.cpp has no caller.

## Environment notes
- HL2 VMFs: E:/legoj/Documents/SourceModding/HL2-MapPack; gm_fightspace_redux: E:/legoj/Documents/SourceModding/gmod projects/gm_fightspace_redux/mapsrc. Compiled with -game Source SDK Base 2013 Multiplayer/hl2mp.
- Exact vvis on gm_fightspace_redux (3737 clusters) ran over 4 h without finishing; use vvis_optix -mergeflow (45 s).
- fightspace3_unittest under plain hl2mp has no detail props (its .vbsp and legoj15 materials are missing); the #107 numbers used a scratch game dir giving nature/blenddirtgrass001a a %detailtype.
- The Bash tool processes backslashes inside quoted heredocs; write Python edit scripts with the Write tool instead.

## Delegation log
- impl (Sonnet) #107: done in one attempt, no escalation; good report (found the -onlyprops gap and the cubemap nondeterminism).
- reviewer (Haiku) on 1420cff7..d788739e: PASS WITH NITS; one valid medium (-hintprotect text overclaimed vs water/slime), lows acted on in 6efdea39.
- review_fast (shop26 + glm-flash) on the same range: lows only, both found the orphaned AddWindingToPrimverts; shop26's -insert_search_path claim was wrong (filesystem_init.cpp reads it).
- Round 2 (d788739e..060c85c1): reviewer (Haiku) PASS WITH NITS (index spaces, mesh layout, lifetime, -onlyprops all confirmed); acted on: the HDR cube called GenerateSpheremap on a non-DEFAULT format (now skipped, spheremap zeroed), docs "Not covered" gaps. Not acted on (low): every displacement is meshed up front (~28 KB per power-4 disp, estimate), pre-existing unguarded mapdispinfo index in EmitDetailModels under -onlyprops. glm-flash approve, no findings; shop26 timed out at 2700 s with no findings in its partial.
- Round 3 (ca1d00cd): glm-flash approve, deepseek-flash (stand-in, shop26 busy) approve; both flagged the same sewn-seam wording in docs/detailclip.md, fixed in the last docs commit without another round (wording only, after round three).

---

# Handoff, 2026-11-11 (wave 1C: static prop fixes)

Branch `claude/wave1-staticprop-fixes-f0d7f2`, not merged, not pushed. One commit per issue, then review fixes.

## Done
- #70 (560d2161): LoadStudioModel runs Proplm_ValidateMdl before IsStaticProp; GetCollisionModel checks the VVD (id, version, checksum, finite verts, fixups, mesh ranges) before the hull. A NaN VVD vertex crashed (rc 139) and a misaligned studiohdr2index Errored (rc 1); both now warn, drop the prop, rc 0. ValidateMdl also checks mesh->model back-pointers, the name field, keyvalue text and (9ab43055) the bone table.
- #71 (1b893667): a failed decompile now falls through to flag patching. Checked with a flag-cleared fridge and no studiomdl: pak gains the patched MDL, VVD, VTX, PHY.
- #108 (b4aeba6e): real. 400 concentric nodraw rings with doorways at -blocksize 0 give a 1206-deep tree; old build died 0xC0000409, new one places the prop. Node path is a CUtlVector, plane list on the heap. d1_trainstation_03 is 27 deep at -blocksize 0; a chain of 1100 water brushes only 17 (brush order is not spatial).
- #62 (051a7d56): WriteSMDFromModel uses the shared loader. SMDs byte-identical for fridge, train001, combine_interface001, door01_left. trainstation_02_hrcs sprp unchanged apart from offsets 31 and 44-55, which also differ base-vs-base (#106); plm2 identical. VRAD left alone: its walkers use the SDK's Studio_LoadVertexes, not a copy.
- #63 (680a2d39): ParseGameLump inflates LZMA sub-lumps (bounded by the game lump); LoadBSPFile Errors clearly on whole-lump compression. Stock `bspzip -repack` compresses nothing; `-repack -compress` compresses every lump, which no tool here loads. With only plm2 compressed (stock blob spliced), old VRAD said "version 1095588428", new one bakes the same VTF as the plain map.
- Proplm suite (uv2, rebake, vrad) passes on the final build.

## Open / follow-up candidates (not filed)
- VBSP's CacheVertexData keeps the raw VVD and the stock hull reads it without fixups, so models with VVD fixups get their per-mesh hulls from the wrong vertices (pre-existing, traced by the Haiku reviewer, not run).
- ComputeConvexHull's stackalloc(numvertices * 8) is unbounded (needs a corrupt or >131k-vertex mesh).

## Work files (scratchpad, not kept)
Fuzz game dirs, ring/chain VMF generators, stand-in studiomdl for SMD capture, spliced compressed-plm2 BSP. Recipes are in the commit messages.

## Delegation log
- reviewer (Haiku) on 1420cff7..680a2d39: pass with nits; one real gap (bone table), one stale doc; one misread (bRequireTrilists is false in the SMD writer). Fixed in 9ab43055.
- review_fast on 1420cff7..680a2d39: glm-flash only (shop26 busy, deepseek-flash stand-in failed to launch), 3 lows, two overlapping Haiku's; all fixed (9ab43055, 5a9d8206).
- review_fast on 680a2d39..5a9d8206 (final sha): shop26 (qwen3.8-27b) approve with two notes, glm-flash approve, no findings. Round closed.
- Implementation by the orchestrator. No escalations.

---

# Handoff, 2026-11-11 (wave 1 B: VVIS, #51 #89 #109)

Branch `claude/wave1-vvis-509f38`, not merged, not pushed.

## Done
- #51 (d5934b57, d6e9f5e2): one portal-flow recursion. `-trace` runs through `RunPortalFlowMT(numSorted)`; the stock `RecursiveLeafFlow` / `PortalFlow` and the WIN32-only MPI path (`mpivis.*`, the `MPI` blocks) are deleted. PVS byte-identical on cm_laststand, d1_trainstation_02_hrcs, ddd_market, validation, validation_harder; `-threads 1 -trace` linefiles identical to the old build for 8 cluster pairs, three of them dead-end stop clusters. `-trace` now stops at the first chain found.
- #89 (4e15f079): the default flow's geometry is double from the parsed `.prt` on (`visvec_t` in `vis.h`; `flow.cpp` and the two geometry helpers in `vvis.cpp` under a pinned floating-point model). Rules and the 0.01 epsilon unchanged.
- #109 (ed7361a2, b3911b63): `run_mergeflow_tests.py` checks restated; README and `-mergeflow` help no longer overclaim.

## #89 measurements (for #104)
- Reproduction: `python -I game/bin/x64/unit_test/vvis_sightline/run_sightline_tests.py`. Two chains cut from viscluster-less gm_fightspace_redux (32 portals / 17,300 units, 21 portals / 13,600 units), each with a segment proven in exact arithmetic to pass inside every portal. The float build leaves the far cluster out; the double build keeps it.
- The two chains named in the issue (7123->12874, 11260->11919) do NOT fail in vvis itself, only in the prtvis float port: prtvis builds `/fp:precise`, vvis `/fp:fast`, and the windows drift apart by step 8. Whether a float chain survives is close to a coin flip on rounding; a prtvis float trace does not predict vvis per chain.
- Rate: about 5,000 near-grazing ray chains from bases 7123 and 11260 gave 13 that float loses; 11,200 chains from random bases gave none.
- Where float loses them: the second `ClipToSeperators` call at the last portal. The stored window is already wrong (base 7123: a 0.0098-unit kink, 10 float ulps at z = 13165, amplified 29 times by the lever arm, so `fliptest` picks the wrong side). Exact arithmetic on the same float inputs makes the same wrong decision, so widening one step's maths would not have fixed it.
- Superset check against the float build: four maps byte-identical, d1_trainstation_02_hrcs gains one cluster pair (457 <-> 635) and loses none. Thread independence holds (`-threads 1` equals the default on four maps).
- Cost: not resolvable on this box today. Interleaved medians of flow time, float vs double: validation_harder 22.5 / 23.2 s, ddd_market 36.2 / 40.1 s, d1_trainstation_02_hrcs 115.6 / 105.8 s; same-round ratios ran 0.84 to 1.41 with another session's vvis holding the CPU at 100%. Read it as "a few percent either way"; measure again on a quiet box before #104 relies on it.
- Two rule risks double does not remove (candidates for #104): `fliptest` trusts the first source vertex outside the epsilon band, which assumes a convex window; and a separator the pass straddles by less than 0.01 is accepted, after which `flipclip` cuts the target further along the ray. The base-11260 fixture passes in double only because its micro-edge comes out with another orientation.

## Next
1. The final third-party review ran on the Kimi stand-in only (dgx and glm-5.3 `launch_failed`); a dgx or glm-5.3 pass over 1420cff7..HEAD is still owed if those lanes matter for the merge.
2. #110 holds every leftover: the redundant `g_pMergePortals` copy, `vvis_dll.vpc` MPI entries, dead declarations, garbled usage text, the fixed stack reserve, the `qsort` tie-break, correcting #89's text.
3. Re-run `run_compare_tests.ps1 -Tool vvis`; it has not run since #89.
4. Re-time float vs double on a quiet box (scratch binaries are gone with the session; build d6e9f5e2 and HEAD).
5. Not done from #109: fixtures that exercise the hull limit, the rectangle fallback and 64-point windings; a fixture generator.

## Open questions
- "Exact" for VVIS used to mean equal to `-threads 1` stock float vvis. After #89 the default flow is its own reference (same at any thread count), and differs from Valve's by the pairs float dropped. `vvis_tests.psd1`'s ref-cpu leg compares with a tolerance, so it still runs; nobody has re-run that harness.
- Nothing here was looked at in game.

## Environment notes
- A `.vpc` edit makes the pre-build `vpc -crc2` step fail (MSB3073) until `createallprojects.bat` is re-run; after merging this branch, re-run it in the main checkout.
- `\n` inside a Bash-tool heredoc reaches Python as a real newline; write edit scripts with the Write tool.

## Delegation log
- impl-opus (#89 reproduction): ok, found that the issue's chains do not reproduce in vvis and searched for ones that do. Same agent continued for the fix: ok, first attempt passed every check. No escalation.
- #51 and #109 implemented by the orchestrator (serial, small).
- reviewer (Haiku) on #51: pass with nits, one real low (trace pre-pass ordering) that both third-party lanes also raised as medium; fixed in d6e9f5e2. reviewer on #89/#109: pass with nits, one medium (README line made false by #89); fixed in b3911b63.
- review_fast on d5934b57: shop26 + glm-flash, same two findings as Haiku. review_fast round 2 on d6e9f5e2: all three lanes `launch_failed` (infrastructure), no verdict; that commit is covered by the final review range instead.
- review_fast on d6e9f5e2..ed7361a2 (#89, #109): shop26 approve (1 low, 2 notes), glm-flash approve (1 note). Acted on: the mergeflow test's "tighter" check is now asserted even when -fast adds nothing; one comment reworded. Not acted on: stack reserve is a fixed 32 MB while `pstack_t` grew about 500 bytes a frame (the theoretical worst case already exceeded the reserve before this change); a zero-area portal from a corrupt .prt now gets a zero normal where stock gave (0,0,1).
- final-review (Fable, low) on 1420cff7..461dfdb5: ship with follow-ups, nothing blocking. Acted on: the sight-line test also runs `-threads 1` and compares rows; `vvis_tests.psd1` header; `-trace` usage mentions `-threads 1`. The rest is #110.
- review_final on 1420cff7..461dfdb5: dgx and glm-5.3 both `launch_failed`; the Kimi stand-in ran: request-changes, 1 medium, 4 low. Medium (static, arithmetic checked): `pstack_t` grew to 9,168 bytes, so the 32 MB stack reserve held about 5% fewer recursion levels than before; reserve raised to 64 MB (address space only), still no depth check (#110). Lows: the stop-only trace item skipped the INT_MAX item check (fixed); default-flow thread comparison in the sight-line test (already added in 53428d84); no `-trace` test (not added: a debugging aid, checked by hand against the old build); vpc and dead-declaration leftovers (#110).
- review_fast on 461dfdb5..5fcb1e85: shop26 approve, glm-flash approve; both raised the same low (the sight-line thread check did not compare the two runs' cluster counts), fixed in the commit after. That last commit is a three-line test change and was not gated again.

---

# Handoff, 2026-11-11 (wave 1 E: Python tooling, branch claude/wave1-python-tooling-d7bb25)

## Done
- #80 3976d258 (+ GUI string fix 79a2d972): `--max-lightmap-dim` reaches every vbsp_lmo call, is in the cache key, validated 2..125, warned about at the end of a non-default run.
- #79 78865473: `--chop` never carves texlight sides.
- #86 f29edd92: under `--chop`, never-visible BSP faces are promotable in the carver, so the hidden part of a partly visible side is carved off and maxed. Policy: carving, not area weighting (area weighting coarsens faces a player sees). docs/lightmap_carving.md has the section.
- #66 f20377c9: one VBSP re-count after strict unification / floors change a scale; that count is what the budget check reads.
- #75 9b3fb656: `_coplanar_key` + `_edge_components` are the one grouping definition; the fallback unifier and `--strict-coplanar` use them.
- #91: no code change needed. All eight lows were fixed on 2026-11-08 (6f40cc2c, 52111d02, cad9d5db), before the issue was filed from the older df8a8031 snapshot. Checked 2026-11-11 by running lmo_report: the skipped text names "a stage outside the solver"; stranding says "Nothing came after it" when skip-ahead used 0 calls and "carried on" only when it used some; the summary header is "moved outside the solver"; `bspwalk_args` is in `_REPORT_ARGS`; `over_budget_scale64` is gone from the docs and report script (an over-budget run writes no report); before_solver is explained as auto-compile's up-front raise, which is the only way it arises; the --vis-debug material is covered by test_geometry_extents (cad9d5db).

- #83 0abf4c2e: report-and-warn, never cap. `vrad_patches.py` replays VBSP's SubdivideFace and VRAD's SubdividePatch on the baseline BSP. Own-scale counts are within 0.06% of VRAD on trainstation, and the rescaled prediction is within 2% (transfer growth 3.3x vs 3.25x measured). It warns at a 2x transfer growth. A VMF-only estimate was tried and dropped (24% off).
- c96a399a: review follow-ups. Default-dimension runs keep the pre-#80 cache key, and the --chop hidden-face exposure is documented.
- #32 ec86c463: vmt_checker and the InstancePath lookup go through gameinfo_search. Same %detailtype set on trainstation/hl2mp. InstancePath searches only the GAME entries (9e686915).
- Review fixes to the #83 counter: 9e686915, eb8c7d08, 48bc727d, c797ac29.
  - Every nonzero-area face gets a patch.
  - Carved pieces are counted at their own scales.
  - Face flags decide VBSP chop and VRAD subdivision on every path.
  - Never-chopped faces are counted per BSP face.
  - Own-scale counts on trainstation: 2,492,933 / 4,635,717 against VRAD's 2,492,962 / 4,635,888.

## Not done / follow-ups
- Haiku nit, not acted on: `count_vertices`/`compile_bsp` default `max_lightmap_dim=None` (VBSP's 32), so a future caller that forgets it reintroduces #80 silently. Making it required touches callers outside lmoptimizer.
- `vis_simulator.py` compiles at VBSP's default dimension and has no option for it.
- #85 (whether bspwalk's hidden verdicts on partly visible sides are right) now also bounds #86's exposure.
- vrad_patches approximations, adjudicated after review round 3:
  - A plain or NOCHOP side recounted coarser is counted from its VMF polygon, so BSP leaf splits are not modelled.
  - A NOLIGHT displacement that shares a texinfo with an emitting brush face is counted unsplit.
  - With version-0 side-ID lumps, the geometric match can add a coplanar side that is not on the face. This is not simply "high": it moves the before and after counts together and can hide growth. lmoptimizer's own baselines write version 1.

## Delegation log
- reviewer (Haiku) on 3976d258, 78865473, f29edd92: PASS WITH NITS. Its one high, the GUI parse error, was already fixed in 79a2d972. A medium on the #86 exposure was documented (c96a399a). A low on the cache key was fixed (c96a399a). Nits were adjudicated: one kept as a follow-up, the rest are text only. Useful: it ran a 1,500-layout carver differential.
- reviewer (Haiku) on f20377c9..ec86c463: PASS WITH NITS. Fixed: the InstancePath BASE_PATH/platform leak and the VRAD sky/nodraw/displacement rules (9e686915). Kept as-is: the strict unifier's missing tool/detail exclusions (pre-existing) and the VPK failure cache.
- review_fast round 1 on 1420cff7..ec86c463: all three lanes failed to launch. The 711 MB repo snapshot timed out unpacking on s1, an infrastructure failure. Retried on a 2 MB slice repo in the scratchpad (the touched Python plus vrad.cpp, faces.cpp and map.cpp): glm-flash approved with 3 lows; deepseek-flash (shop26 was busy) requested changes with 1 medium (ran it; real) and 2 lows. All fixed in eb8c7d08, except the cost low, which became the no-change skip.
- Fix round 2 (eb8c7d08): shop26 and glm-flash approved (notes taken in 48bc727d). Haiku FAIL: carved NOCHOP pieces were subdivided (ran; real; fixed in 48bc727d).
- Fix round 3 (48bc727d): shop26 and glm-flash approved. Haiku FAIL: a NOLIGHT side split over several faces was counted once (ran on trainstation; real; fixed in c797ac29). Round three was the limit, so the remaining items were adjudicated by the orchestrator (above). c797ac29 was not re-reviewed: it is a two-condition gate, checked by restoring Haiku's per-face trainstation totals and its synthetic split-face case.
- Haiku was the most useful reviewer this session: every round it ran harnesses and found real value bugs. DeepSeek also ran its finding. shop26 found nothing of substance.

---

# Handoff, 2026-11-09 (VBSP visibility session)

## Done
- Surveyed what VBSP can do for in-game performance and PVS quality; filed #93-#105.
- #96 shipped and closed: `vbsp_lmo -blocksize N` (power of two 1024..16384) and `-blocksize 0` (no grid). Merged to master as e7ffd982 and pushed. Default output is byte-identical to the previous build (.prt, d1_trainstation_03).
- `game/bin/x64/pvs_cost.py`: volume-weighted expected leaves/faces/triangles in a BSP's PVS, for comparing compiles that cut space differently.
- Measurements are in the #96 comments. Short form: on open gm_fightspace_nocl the grid buys nothing (off: 4.7x fewer clusters, 20x smaller vis lump, same triangles in the PVS); on indoor d1_trainstation_03 off is about 15% worse than stock and 2048-4096 about 5% better.

## In progress
- Nothing mid-edit. Master and the worktree branch `claude/vbsp-visibility-alternatives-69ac36` are clean apart from this file.

## Next
1. #108 (new, from the final review): the static prop leaf walk has a fixed 1024-deep node buffer that a -blocksize 0 tree could exceed. Unverified static claim; verify, measure real tree depths, fix.
2. #93: func_viscluster picks the lowest-indexed overlapping cluster (confirmed by reading; one-line fix, changes PRT on maps with overlapping visclusters).
3. #105: adaptive block grid, the follow-up the #96 numbers argue for.
4. #97: automatic areaportals at portal-graph chokepoints (first real feature; start with an offline .prt prototype).

## Final review of #96 (ran after the merge)
- glm-5.3: no blocking defect. Two notes, not acted on: `-blocksize 0 -noprune` emits the fragmented exterior and prints "node without a volume" warnings; `-blocksize 00` / `+0` are rejected with a message that lists 0 as valid.
- kimi (stand-in, dgx was busy): one high, filed as #108.

## Open questions
- No -blocksize variant has been looked at in game.
- Exact vvis on d1_trainstation_03 went from 6 s at 1024 to 15-26 s at every other size, repeatably. Not investigated.
- #94 (hint gate reads only the last brush tested) is still an unverified lead.
- #100: what replaces func_viscluster once viscluster-less vis is fast. Decision for the user.
- pvs_cost.py does not count static props.

## Environment notes
- From our bin, `-game` pointing at `Half-Life 2/hl2` or `Source SDK Base 2013 Singleplayer/hl2` fails with "Can't load MaterialSystem.dll" (same symptom as #90). `Source SDK Base 2013 Multiplayer/sourcetest` works.
- Pass the `.vmf` extension explicitly when the path has a dotted directory such as `.claude`; without it vbsp cannot open the file.
- Master's generated .vcxproj files were stale after the -detailclip merge (link errors); `createallprojects.bat` was re-run in the main checkout on 2026-11-09.
- Work files: `.claude/worktrees/vbsp-visibility-alternatives-69ac36/game/bin/x64/unit_test/unit_test_output/vbsp_blocksize/` (ignored).

## Delegation log
- scout (VBSP survey): ok. reviewer (Haiku): one valid high on round 1. review_fast x2, review_final x1: see #96 comments. Implementation by the orchestrator. No escalations.

---

# Handoff, 2026-11-09 (VBSP detail prop clipping session, #92)

## Done
- #92 shipped and closed: `vbsp_lmo -detailclip` / `-detailclip_shrink <f>` (default 0.5) drops auto-placed detail props buried in, or whose shrunk box overlaps, visible solid world/func_detail brushes or static prop LOD0 triangles. Displacement brushes are excluded. Flag off = unchanged output; flag on only removes props. Merged to master as 1b2aebd5, **not pushed**. Design and limits: docs/detailclip.md.
- Follow-ups filed: #106 (detail/static prop lumps not byte-reproducible: unset padding), #107 (displacement terrain as an obstacle).

## Final review of #92 (finished after the stop)
- glm-5.3: approve. dgx: comment, no blocking defect. Both confirm flag-off identity and the subset invariant; glm-5.3 ported the SAT and grid to Python and matched 16 scenarios plus 12,000 random queries.
- Low findings, not yet acted on (all flag-on only):
  - Sprites/billboards on downward-facing surfaces (ceilings) are never overlap-tested: the cut removes the whole upright box. Fall back to the uncut box when nothing survives the cut.
  - Copy `normal` before the DetailClips call in PlaceDetail; the old BUGBUG comment says the optimizer trashes it there (measured runs suggest it is stale).
  - Brush edges under 0.05 units are left out of the SAT axes, so slivers can cause false removals. Add the direction anyway.
  - Sky brushes count as obstacles; document or carve out.
- Notes only: axis dedup tolerance, IDAG models skipped, summary candidate count excludes invalid models.

## Follow-up session, 2026-11-10
- The four lows are fixed: 158f550f (uncut-box fallback, sliver edge axes, `normal` copy, sky brushes documented as obstacles on purpose).
- Haiku review of 158f550f found a real major: sprites were always tested as a world-upright box, but the engine draws orientation-0 sprites in the lump-angle frame, so a ceiling sprite hangs down. The fallback then removed them. Fixed in 25a9e71a: orientation-0 sprites now get a framed square box; screen-aligned sprites keep the upright box. Hanging shapes now shrink toward their top.
- Checked: fightspace removes 2047 (was 2041) and the subset still holds. A grass floor+ceiling test room removes all screen-aligned ceiling sprites and keeps 165/180 hanging ones. The generator is not kept; it's a 40-line scratch script.
- vbsp_lmo.exe in game/bin/x64 is rebuilt from master (has -detailclip).
- Delegation: reviewer (Haiku) found the orientation major (the two fast-gate lanes missed it); review_fast on 158f550f: shop26 + glm-flash, lows only (fallback reaches sunk shapes on floors, now documented).

## Next
1. Push master when the user says so (#96, #92 and these follow-ups all sit on master).

## Open questions
- -detailclip not yet checked in game.
- Worktree `claude/vbsp-detail-prop-collision-95559d` is merged and clean; can be archived.

## #39 session, 2026-11-14 (branch `claude/issue-39-optimization-ba61de`, not merged, not pushed)
Goal (user): bspwalk's tier B eye set must not depend on free RAM, and must not trade quality for memory. Five steps, posted on #39: (1) the rule, (2) smaller eye set (shell, clipped path chords), (3) smaller sample, (4) samples on demand behind a cache, (5) spend the headroom on quality (refine the eyes of faces still hidden).

- Stage A, e526a428 + 16814726: shell sampling from per-line spans, path chords clipped to outside the poly pieces, `-eyeconfirm` default 24. d1_trainstation_02 at 8u: 25.6M samples to 4.2M; at 4u 116.9M to 14.8M. Tiers the same at any thread count.
- Stage B part 1, 364702db + 4cf8c1d8: `EyeStore` (`bw_eyestore.*`), tiles made on demand, LRU cache (`-eyecache`, default 4096 MB), 64-bit eye ids, `-eyeverify`, suite `bspwalk_cache`. Tiers identical to the build before the store at four cache sizes and two thread counts.
- Measured with the guard switched off (throwaway build): fightspace3 at a true 8u runs in 502 s, 8.9 GB peak, 261.8M samples (the full lattice estimate is 11.0 billion); the old code widened to 30.5u. The face pass is 350 s of that: every face scans every straddling tile twice (count, then pick), bound by memory bandwidth.
- Known quality item, to settle at the end: under the shell three faces of d1 turn hidden besides the ten leak faces of #134 (1604 at 8u; 2608 and 7154 at 4u). Each was seen only from an interior lattice point through nodraw brush sides. Step 5 is meant to recover them.
- Issues filed: #134 (a grazing ray inside one brush's 1/32u shrink margin counts as a sight line), #137 (a sliver node's eye hull runs thousands of units past its polygon).
- Tools: `.agents/scripts/bspwalk_tier_diff.py` (tier diff between runs or builds; `--same`).

### Delegation log (#39)
- `scout` (Haiku) x2, eye volume and eye consumers fact sheets: accurate; the consumers scout also found the worktree lacked vbsp/vvis binaries.
- `impl-opus`, stage A: started at impl-opus, not `implement_single` (a rewrite of the eye sampler that has to iterate against the MSVC/CUDA build, the GPU and corpus runs). Passed every check first attempt, one context reset; found and fixed its own tile/node-box bug (26 clusters lost every sample), root cause filed as #137.
- `reviewer` (Haiku), stage A: no real defect; verdict FAIL on an item the brief deferred to stage B; useful minors (doc and comment errors).
- `review_fast`, stage A: shop26 `lane_busy`, deepseek-flash stood in; glm-flash and deepseek-flash each rebuilt the functions in standalone harnesses; one medium (perf) and lows, all carried forward.
- `impl-opus`, stage B part 1: same reason for the tier. Passed every check first attempt; three mutants; deviated once, on purpose and reported (cluster facts need every tile, so `ComputeAll` up front).
- `reviewer` (Haiku), stage B part 1: found an undisclosed rule change (a sample that rounds into a cluster no piece touches no longer adds that cluster) and a wrong comment about it; zero such samples on any measured map, rule kept and documented. Also a copyable pin set (latent double release) and a test that matched message wording. All fixed in 4cf8c1d8.
- `review_fast`, stage B part 1: shop26 (Qwen3.8-27B) and glm-flash both finished, no stand-in. Two lows: the cluster rule change (weighed, accepted) and no guard on the store's pin count (sent to the part 2a implementer). glm-flash stress-tested a standalone model of the Pin/Evict protocol under ASan/TSan and simulated the spare-sample compaction at different cadences: no defect.
- `impl` (Sonnet), stage B part 2a (guard removed, complete tile lists, needed clusters only): started at `impl`, not `implement_single` (the bar is tier identity on corpus runs with the MSVC/CUDA build and the GPU, which the container lacks). Passed every check first attempt, no escalation, four mutants each caught by a named check; also fixed a usage line that printed `5%` wrong.
- `reviewer` (Haiku), stage B part 2a: pass with nits, no defect. It traced the tile-list claim through VBSP's leaf bounds (`portals.cpp`, `writebsp.cpp`) and the needed-cluster set against every reader. Worth acting on: a sample outside its cluster's tile list now stops the run; falling back to generating every tile, with a warning, is kinder and as safe (to do after part 2b).
- `review_fast`, stage B part 2a: shop26 and glm-flash both finished, no stand-in; one low between them, the same point as the Haiku reviewer (the tile lists rest on VBSP leaf boxes holding their cell). glm-flash brute-forced the tile-range arithmetic (9.6M cases) and re-implemented the facts merge (400 random trials): no failure. Checked here against the runs: 0 samples outside their cluster's list on the fixtures, d1 at 8u and 4u, and all 261.8M samples of fightspace3.
- `impl-opus`, stage B part 2b (batched, tile-major face pass; sweep kernel with a rank buffer): impl-opus because it restructures the face pass and changes OptiX device code. Tiers identical to part 2a at every cache, batch and thread setting, first attempt, no escalation; two kernel mutants caught. It corrected my brief twice: fightspace3's 350 s face pass was the per-mirror setup, not the faces, and the small-cache memory peak came from the generator's scratch, not from pinned tiles. One target missed and explained: d1 at 4u face pass 3.6 s against 3.4 s, bound by the CPU re-test of the kernel's clear pairs against one-way occluders.
- Measured after part 2b (2026-11-14): fightspace3 at 8u, 154 s total (539 s after part 2a, and 30.5u before #39), face pass under 1 s, 9.2 GB peak; with `-eyecache 512` 293 s and 6.7 GB, same tiers. d1 at 8u unchanged (9.7 s), at 4u 12.1 s (13.6 s).
- `reviewer` (Haiku), stage B part 2b: pass with nits. It ran things: tier diffs on all 29 fixtures at the default and at `-eyespacing 2` (which reaches thinning and the sweep), batch sizes 1 to 3, `-eyecache 1`, `-cpuvis` against the GPU kernel, all identical. Found a gap older than this work (a capped displacement mirror whose picks all fall behind its plane was skipped instead of swept), a memory comment that overclaimed and a write before a check; all sent to the stage C implementer.
- `review_fast`, stage B part 2b: shop26 and glm-flash both finished, no stand-in. shop26: no finding. glm-flash: one medium, static, that ran nothing: the sweep kernel launches (rays, eyes, 1) and "CUDA's grid Y limit of 65,535" would fail every chunk over that. Refuted by the run: d1 at 4u sweeps 6.8M eyes in chunks of up to 262,144 with `gpu_launch_failures` 0 (an OptiX launch size is not a CUDA grid; the fan kernel launches the same shape with millions of eyes).
- `impl-opus`, stage C (refinement levels, `-eyerefine`, default 2): impl-opus because the generator's spacing had to become per store and the face pass re-entrant per level. Every check passed first attempt, no escalation; one mutant. It found that the half-spacing lattice does not contain the coarser one where under-cover chords are concerned and fixed it (a level takes the coarser levels' chords too), and it reported the cost plainly: the generator's scratch, not the cache, sets the memory peak at fine levels.
- Measured after stage C (2026-11-14), d1_trainstation_02 at the default: 160 tier B hidden (187 with `-eyerefine 0`); level 1 (4u) sees 24 of 187 faces in 5.6 s, level 2 (2u) 3 of 163 in 15 s, level 3 none. 30 s and 5.5 GB peak in all, against 9.7 s and 1.8 GB without levels. Against the tool before #39 with `-eyeconfirm 24`: at 8u (11 s, 2.4 GB) and at 4u (40 s, 5.4 GB) the new default hides only the ten leak faces of #134 and 8478 (which the old GPU fan marked through its margins; its CPU replay crosses it with no ray), and sees 27 and 4 faces more. With `-eyerefine 1` face 1604 is lost as well.
- Open after stage C: the three faces level 2 adds on d1 (1604, 5567, 8628) and 2609 at level 1 are seen along rays within 0.0001u of a brush edge where brushes stack (the #134 kind); the peak at fine levels is the tile generator's per-thread scratch (15 GB at `-eyerefine 3` on d1); d1 at 2u has 112 samples in tile 322 that lie in no cluster an eye piece touches.
- `final-review` (Fable low), whole branch at 52af091c: ship with follow-ups, read only. It found what four fast gates had not: the shell's proof needs the eye volume to hold no occluder, which fails in sky-camera layers (the mapped copy is not carved by skybox brushes) and where a piece reaches across an occluder; refinement cannot recover that. Also: the levels' early stop trades quality for time, `-eyeverify` checks level 0 only, unplaced samples never reach the JSON, a few leftovers. All sent to a stage D implementer; fightspace3 at the default was run after it asked (159 s, 9.0 GB, no level runs). Its view on the default: keep `-eyerefine 2`.
- Follow-ups filed during #39: #138 (`-eyemaxsamples` estimate), #139 (rays from the face into the eye volume), #140 (capped-mirror sweep and mirror eye memory), #141 (one-way occluders on the GPU), #142 (generator scratch sets the peak at fine levels), #143 (samples in a cluster no eye piece is marked for).
- `reviewer` (Haiku), stage C: pass with nits. Ran d1 at `-eyespacing 32` across the levels (179, 178, 177 hidden, never a face added to the hidden set), `-eyerefine 0` against the previous build on d1 and 12 fixtures, and the cache, thread and batch variants: all as required. One doc claim was false as written (the shell at S/2 does not hold every sample the shell at S keeps; the lattice does, and the cluster rule covers the rest); sent to stage D with two naming and comment nits.
- `review_fast`, stage C: shop26 and glm-flash both finished, no stand-in; two lows. shop26 found the same false containment sentence as the Haiku reviewer, with a cleaner counter-example (two reviewers agreeing); glm-flash found `-eyerefine` missing from one option list in the doc. Both sent to stage D.
- `review_final`, whole branch at 52af091c: dgx (Qwen3.8-flash, 39 min) and glm-5.3 (15 min) both finished; the Kimi hedge was not needed. One medium, static: the shell on/off decision is written in three places that disagree for a base spacing between 16u and 32u, and the selftest's refinement check takes the path production does not. Six lows: stale names and a comment that overclaims on eviction, `EyePinSet` used by the selftest only, the thinning path never reached by the cache suite, a no-vis diagnostics question (my fightspace3 runs do not show it), and the tile-list residual risk already documented. All sent to stage D.
- `impl-opus`, stage D (the shell's gap next to occluders inside the eye volume, plus the final-review items): test first, it built fixture f30 (a sky room behind a slab inside the mapped eye volume) that the stage C build fails and the tool before #39 passes, then the keep rule; every check passed. The rule as I briefed it ("within one lattice step of any occluder") was too wide: fightspace3 went from 261.8M to 350.4M samples and out of the default cache (141 s to 265 s). It did not trace why although the brief asked; resumed with a follow-up to attribute the keeps and to count only occluders that reach into the eye volume.
- Stage D follow-up, same `impl-opus`: it attributed the keeps as asked. Not what I expected: 94% of fightspace3's and 86% of d1's lie more than 1u inside a solid, because a few huge eye pieces run through solids (water volume hulls, the #137 node piece, arcs through brushes whose water material is not mounted). So the penetration filter I had planned was dropped, and the rule became a skin: within one lattice step of an occluder's surface, either side. The over-reaching pieces are filed as #144.
- Stage D, final form (same `impl-opus`, third round): the skin rule. Every check passed; no escalation. Measured: fightspace3 271,979,401 samples (261,756,589 without the rule), no tile made again, same tiers; d1 4,224,150 samples at 8u (4,155,568), same tiers as stage C at every cache, thread and batch setting; against the tool before #39 at 8u and 4u still only the ten leak faces and 8478; `-eyeverify` passes at levels 0, 1 and 2; fixture f30 fails on the stage C build (faces 4 and 5 hidden) and passes now.
- `reviewer` (Haiku), stage D: verdict FAIL on a test-only helper (`SampleEyePiece` passed the spacing where the layer scale now goes, so the older selftest checks sampled with the shell off; no production caller, no tier affected). A real slip and a one-token fix, with a selftest check added that pins the helper to the shell. Also right: the skin's argument overclaimed for pencils narrower than a step (it measured f30 hidden at 12u without levels), and `-eyeverify` shares the keep rule's arithmetic with what it checks. It ran base, stage C and stage D over all 30 fixtures: nothing the old tool or stage C sees is hidden by stage D. Fixed by the orchestrator (under 30 lines); d1 tiers, sample counts and ray counts unchanged by the fix.
- `review_fast`, stage D: shop26 and glm-flash both finished, no stand-in; three lows. glm-flash found the same `SampleEyePiece` slip as the Haiku reviewer (two reviewers agreeing) and stale numbers in the f30 fixture's prose; shop26 noted that the keep rule treats a face tilted under 1e-9 as horizontal (unreachable, left as it is). Fixed with the Haiku findings.

### State at the end of the #39 session (2026-11-14)
- Branch `claude/issue-39-optimization-ba61de`, ten commits over fc306f0f; not merged, not pushed. The finishing commit carries `Closes #39`.
- What bspwalk does now: the tier B eye set is the shell of the lattice plus a one-step skin around occluders inside the eye volume, made per 256u tile on demand behind `-eyecache` (default 4096 MB); nothing reads free memory; only the clusters undecided faces can be seen from are generated; the face pass is batched and tile-major; faces still hidden are tested again at half and a quarter of the spacing (`-eyerefine`, default 2); `-eyeverify` checks every tile at every level.
- Numbers to hold later work against (RTX 3090, 32 threads, quiet machine): d1_trainstation_02 at the default 160 tier B hidden, 30 s, 5.5 GB peak, 4,224,150 samples at 8u; `-eyerefine 0` 187 hidden, 9.7 s, 1.8 GB. fightspace3 at the default: 271,979,401 samples, every face visible, about 150 s, 9.4 GB.
- Suites: `run_suites.sh --only bspwalk_selftest,bspwalk_fixtures,bspwalk_cache,lmoptimizer` (selftest 204 checks, 30 fixtures, cache 37 checks). The fixtures suite takes about a minute now that both levels always run.
- Decisions the user may want to revisit: the default of two levels (level 2 costs 15 s and 2.5 GB on d1 for three faces of the #134 kind; `-eyerefine 1` loses face 1604, which the old tool saw); the levels no longer stop at an empty level (the approved wording said they would).
- Next, in order of value: #144 (eye pieces through solids) and #137, then re-check #134's faces; #143 (unmarked cluster); #142 (generator scratch); #141; #140; #139; #138.
- `reviewer` (Haiku), the finishing commit 7bcb8d50: pass with nits. It checked that the wider grown side can only keep more heights, reasoned that the new selftest check fails on the code before the fix (729 against 386), and re-measured f30 at seven base spacings. Three prose numbers in the fixtures were still off (one of them mine); corrected.
- `review_fast`, the finishing commit: shop26 and glm-flash both finished; three lows, text only (the keep rule's comment and doc named the rounding margin on one side only; the f30 prose again, where the generator's constant is 85 and the walker's own highest jump eye is 85.33, so the prose now gives both). Corrected in the commit after it; comment, docs and fixture prose only, so no further gate.

### #39 branch after merging master (cc840818), 2026-11-14
- Master had gained the sliver prism fix (#77: a prism wider than its floor is no piece) and `-traceeye`. Conflicts in `bspwalk.cpp` and `bw_eyes.cpp`, resolved by the stage D `impl-opus`: both sides kept; `-traceeye` now tests the piece itself (the branch makes no per-piece samples), same printed lines. It found and fixed a false match of its own first version (a flat hull's planes do not bound its flat side).
- New comparison baseline: master's own build (full lattice, guard, sliver fix). The numbers in "State at the end of the #39 session" above are from before the merge; these replace them.
- d1_trainstation_02 at the default: tier A 36, tier B 275 (level 1 sees 25 of 301, level 2 sees 1 of 276), 3,030,274 samples at 8u in 404 tiles, 82 s, 4.6 GB peak. Master at 8u with `-eyeconfirm 24`: 36 + 289, 147 s, 2.7 GB; at 4u: 36 + 266, 42 s, 5.3 GB. The merged build hides only the ten #134 leak faces that master at 8u sees (and 2431, the same kind, against 4u), and sees 24 and 2 faces more. Same tiers with `-eyecache 8`, `-threads 4`, batch 1 and on a rerun; `-eyeverify` clean at levels 0, 1, 2.
- Why d1 is slower than before the merge (30 s): the sliver piece's false eyes kept about 150 faces visible; they are hidden now, and a hidden face is the expensive kind (every candidate swept). Master's own 8u run went the same way.
- Of the four grazing-ray faces noted on #134: 2609 and 5567 are hidden now and 8628 is tier A (their eyes came from the removed piece); 1604 is still seen at level 2, 0.00002u outside brush 992.
- fightspace3 at the default: 271,981,047 samples, every face visible, 154 s, 9.4 GB.
- Suites: selftest 205 checks (master's h1s included), 30 fixtures, cache 37, lmoptimizer.
- Reviews of the merge (07f32636): `reviewer` (Haiku) pass with nits; it ran `-traceeye` on the merged build and on master's at a real eye position (the same four pieces), at a far point (nothing) and at the tolerance's edge, and compared the JSON with and without the option (identical). `review_fast`: shop26 and glm-flash, three lows. All in the log-only trace: its lines could interleave across threads (two reviewers), the wording said "would give a sample" where it tests the piece, and the doc's option list lacked it. Fixed by the orchestrator in the commit after the merge: one block per piece, the node index cleared when its node is done, the wording. Suites pass; d1 tiers unchanged.
- 2026-11-14, on the user's "Merge, don't push": the #39 branch is merged into master with a merge commit (tag `pre-issue39-merge` marks master before it). Pushed to origin the same day on the user's "Push master", with the four commits of the #77 sliver fix that were waiting on master; `Closes #39` was the only closing keyword in the range.

# Handoff, 2026-11-14 (wave 4 review leads, #146 / #147)

The hook's "uncollected" wave4-final group had already been collected; the remaining leads were checked against the code.
- fc18aa90: VRAD's LoadVTXFile reads `.dx90.vtx` first (#146, confirmed by reading, no differing-VTX model to reproduce on); AddPolysForRayTrace no longer returns on a prop with no model/VTX (stock bug: every later prop lost its shadow); VvdMatchesMdl checks id/version and FindVvdPath reserves ".vvd" in VBSP and VRAD; proplm map-name buffer MAX_PATH. Not bugs: pak-name case (zip layer lowercases everywhere), stale .ppl/.vhv (stock).
- a00b66ed + follow-up: dx80 fallback also on an unreadable/short/invalid dx90; SerializeLighting skips unloaded models (stock null deref); stale comments and docs.
- Left: a VTX truncated after a valid header still reads past the buffer (stock, corrupt files only); `-keepstalezip` keeps a lighting file of a prop that stopped loading (stock).
- Delegations: review_fast (shop26, glm-flash) on fc18aa90, approve x2; reviewer (Haiku) on a00b66ed, pass with nits. Implementation by the orchestrator: each edit under ~30 lines from review findings.
- Built on Server1 (vrad, vbsp: 0 errors); all suites pass on fc18aa90's VBSP, proplm and lmoptimizer on the final VRAD. No before/after per-texel bake was run.

# Handoff, 2026-11-15 (#15 integration check rerun; #77 flood runaway)

- Branch `claude/campaign-15-remaining-7d7389` (worktree `.claude/worktrees/campaign-15-remaining-7d7389`): 805dcb83 (RaiseTop compares in float, selftest e3), 40632bfa (review nit), the docs commit. Not merged, not pushed.
- #15 check rerun: results in `docs/bsp_walker_rebuild.md` ("Integration check rerun 2026-11-15"). fightspace3 (gmod): nothing painted hidden. d1 (hl2): 154 sides painted hidden; the user's Hammer pass found faces painted visible that no player sees (cubemap-only, a walk behind the stairs or a 14u dead-view eye there, fall columns, ladder-dismount seeds), none painted hidden that a player sees. #15 stays open until the user calls it.
- Open questions for the user: should the dead-player eye (14u) exist where only it fits; should `info_ladder_dismount` seed the walk or only be reached through its ladder; move #38 (fall columns ignore walls) up.
- Filed: #149 (faces seen only from cubemaps get their own low-priority class, painted `dev/reflectivity_90`).
- Side session "3D viewer for bspwalk face visibility witnesses" (branch `claude/cool-grothendieck-0e311d`): `-tracejson` plus a three.js viewer; not merged here.
- Scratch data (session scratchpad, not durable): gameinfos `games/d1`, `games/fs3`; BSPs `runs/d1orig`, `runs/fs3b`. `runs/d1`'s BSP was overwritten by the user's Hammer compile of the painted VMF (painted materials change the occluders: tiers 31/224 there).
- Delegations: `scout` (Haiku) on the arc-stage crash candidates: useful, but its premise (crash in the arc rounds) was wrong, which it caught itself from the missing log lines. `impl` (Sonnet) on the runaway fix: started at impl, not implement_single, because it needed reproduction on a 35 MB BSP outside the repo under a memory guard; first attempt, no escalation. `reviewer` (Haiku): pass with nits (one applied: the hook sizes the special reached flags). `review_fast`: shop26 one high and one low, both refuted (it took the test lattice as doubling per layer; it is 2 nodes a layer, 41 in all, and the selftest runs); glm-flash none.

# Handoff, 2026-11-15 (#156 bin folder layout)

- On master, not pushed: 6c2c79b8 (dead scripts dropped, 15 test launchers merged into `test_vrad.bat` / `test_vvis.bat`), e0c6faf9 (the move), and the review-fix commit after it.
- Layout: `game/bin/x64` top level = binaries, PTX, `bspwalk_profiles.txt`. `gui/`, `scripts/` (command-line tools), `scripts/lib/` (import-only, plus `binpaths.py`), `tests/<suite>/`, `tests/maps/` (was `unit_test_maps`), `tests/compare/` (PowerShell harnesses; `bsp_unit_tests` is now `tests/compare/maps`), `tests/out/` (all logs). Entry points carry a one-line `sys.path[:0] = ...` preamble for `python -I`. Paths in the entries above this one are the old layout.
- Suites after the move: all 7 pass (`tests/out/logs/20261115_183009_suites`) once VBSP was rebuilt. Before the rebuild `proplm` failed `test_proplm_route_per_prop`: the 04:04 `vbsp_lmo.exe` rejected `-proplightmap` although the option is in the source (93ff2664).
- `compare_harness.ps1 -Tool vrad` fails with "source map not found": `tests/compare/maps` holds only VMFs. Not from the move. Both harnesses `Push-Location` before their `try`, so an early failure leaves the shell in `tests/out/compare`. Both go with #157 (one runner, one harness).
- Not done: `vrad_nextgen.exe` (July build) left in place; `.claude/worktrees` copies still carry the old layout; suite folders under `tests/` no longer ignore arbitrary stray files (run products are still covered by the global rules: `git status` is clean after a full run).
- Delegations: `impl` (Sonnet) for the move, one attempt, accepted; started at impl, not implement_single, because the move carries gigabytes of git-ignored fixtures a container patch cannot express and had to be iterated against the real binaries and suites. Step 1 by the orchestrator (deletions and two 18-line launchers). `reviewer` (Haiku): pass with nits, six lows, four fixed. `review_fast`: glm-flash refused (weekly quota 96%), stand-in deepseek-flash finished with three lows (two matched Haiku's); shop26 errored at 1612 s with partial text and no findings.

# Handoff, 2026-11-15 evening (issue wave: #133 #136 #145 #157 #134 #143 #137 #152 #153 #154)

- On master, not pushed: 10591367 (#136), b0f65cd7 (#133), 1d6ee656 (#145 hardening; the dx80/dx90 lower-LOD item stays open), 1aee094b (#153), fed65a11 (#157), e2ab4662 (#134, #143, #137), and the compare-harness fix after them (VRAD BSPs are found in `tests/maps`; the harness puts the shell back on a throw). Later: d8da0f9a (image_compare prints the decoded-light share; #161 found the byte metric inflates CPU-vs-GPU about 4.5x), b9fcb5dc and bdb5a4b0 (dgx review fixes on #153; leftovers in #162). The dgx review of e2ab4662 (`bw-134-143-137-dgx-20261115-195207-cf15`) was still running at 21:00: read its RESULT.md and act on it. Also d6462abf (#162 item 3; items 1-2 wait on a decision, see the issue) and fb5ac5b5 (#159 item 3).
- #152 and #154 closed with measurements, no default changed; follow-up #158 (constant below 0.25). Review leads filed as #159 (compare harness) and #160 (bspwalk).
- Suites: all 7 pass on the rebuilt VBSP/VRAD (`tests/out/logs/20261115_191911_suites`); bspwalk selftest/fixtures/cache pass after the bspwalk commit (`20261115_200634_suites`).
- bspwalk on d1 (default) after e2ab4662: tier A 31 -> 41, tier B 217 -> 338, visible 9526 -> 9395, face rays 1.34e9 -> 2.94e9; vis time roughly tripled on a loaded box. Time it on a quiet box before judging (#160 item 1).
- Released stale claims (work already on master, remainders need decisions or a GMod session): #115, #38, #100, #64, #77.
- Z.ai weekly quota at 96% (resets 2026-11-19): every implement_single was refused and glm-flash skipped in reviews.
- Delegations:
  - #133, #136, #145, #157: ladder-implement; implement_single refused (quota, below_weekly) -> `impl` (Sonnet), pass at first attempt each. Reviews: #133 shop26 approve + Haiku pass_with_nits; #136 shop26 + deepseek-flash approve, Haiku nits; #145 Haiku pass_with_nits (two more early-return / bounds leads, fixed by the orchestrator), lab review failed (no slot); #157 lab review from the full repo failed (launch_failed), redone from an extract: shop26 approve, deepseek-flash 3 lows (one fixed: `--list`), Haiku nits (two fixed).
  - #134, #143: `impl-opus` directly (needed live reproduction on d1 and the GPU path; not containerisable). One attempt each, fixed. #137: `impl` (Sonnet) for verification; it found the runaway still present and fixed it. Combined review: Haiku pass_with_nits (docs and dedupe fixed by the orchestrator, rest in #160); review_fast had no lane (glm quota, shop26 busy), dgx review launched non-blocking (`bw-134-143-137-dgx-20261115-195207-cf15`).
  - #152/#153/#154: `impl` (Sonnet) directly (iterates against real VBSP/VRAD runs on trainstation). Fixed #153, measured the other two. dgx review launched non-blocking (`lmo-153-dgx-20261115-195602-bab8`).

## 2026-12-01
- #166 closed on the owner's decision: keep the 14u dead view on every reached node (it is parented to a reached body). The owner's wrongly-visible stair backs (13 faces) are `no_eye` on master and tier B on the #195 branch; they are #195's acceptance check.
- #194 (empty "x") closed.
- #97: the 11-26 candidate VMFs were not worth the owner's Hammer look (block-grid and open-air planes; single and pair cuts only find dead ends). Corpus built from the owner's boxobama maps with their areaportals removed (`tests/out/issue97/corpus/`, game `E:/Steam/steamapps/sourcemods/boxobama`); hut = `tests/compare/maps/validation.vmf`. Filed #197 (vbsp_lmo crashes building physics on club and background01; stock VBSP compiles both; their BSP and PRT in the corpus are from the stock build).
- Delegations:
  - #97 min-cut rewrite of `areaportal_candidates.py`: `impl` (Sonnet; starts above GLM because tuning needs the corpus maps, which are not in the repository). Brief: session scratchpad `brief_97.md` (essentials on #97). Branch `claude/issue-97-mincut`.
- #97 min-cut search merged (ef4c80dd), not pushed. `impl` (Sonnet), accepted; fixes by the orchestrator. Reviews: round 1 deepseek-flash (stand-in for busy shop26) and glm-flash, comments and approve, lows only; Haiku FAIL on the brief's wrong hut fixture (replaced by `validation_vrad_quick.vmf`, which matches 1 of 1). Round 2: shop26 and glm-flash approve; Haiku FAIL on an incomplete plane-parse fix (fixed). Round 3: both approve; Haiku PASS WITH NITS; the remaining lows adjudicated and fixed by the orchestrator (7716a087). Waiting on the owner's Hammer look at `tests/out/issue97/mincut/*.cuts.vmf`.
- #97 parked by the owner after judging the min-cut candidates on boxobama01 a mess (off-grid, free-standing portals, leaky window sets). Rebrief on #97: VBSP-side, framed openings only, validated by VBSP's area flood, on only for maps with zero areaportals. `areaportal_candidates.py` stays as an experiment, not tuned further.
