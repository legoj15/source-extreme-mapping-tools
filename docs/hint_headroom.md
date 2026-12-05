# Issue #99: what do mapper-placed hints buy a player-side PVS (headroom measurement)

Measured on the dev box, shared with other agents, 2026-12-04. Branch `claude/issue-99`, commit a43f2e4c (worktree `C:/Users/legoj/AppData/Local/Temp/claude/s/588920680145/scratchpad/wt/vbsp99`, not pushed). Only `.agents/scripts/blockgrid_sweep.py` and its AGENTS.md line changed; the tools (`vbsp_lmo.exe`, `vvis_optix.exe`) are the main checkout's binaries, used read-only.

## Conclusion by the eval's decision rule

The rule said: if removing every hint changes ground seen, props and world triangles by less than the grid-position spread on nearly every map, park or close #99. **That is not what was measured.** Of 13 Valve maps that carry compiled hint brushes, 5 show a clear loss when the hints are removed, at every grid position measured and far beyond the grid spread; 7 show nothing beyond noise; 1 (d2_prison_07) could only be measured at one position and shows nothing.

| clear gain from the mapper's hints | ground seen, hinted -> stripped | props in view | world triangles in view |
|---|---|---|---|
| d2_prison_01 | 66.4 -> 77.1 % (+15 to +17 %) | +21 to +22 % | +18 % |
| d1_canals_11 | 26.9 -> 32.1 % (+18.5 to +20 %) | +17 to +20 % | +20 to +25 % |
| d3_citadel_03 | 31.5 -> 34.4 % (+7 to +12.5 %) | +7 to +12 % | +10 to +15 % |
| d1_canals_06 | 22.0 -> 23.8 % (+8 %) | +8 to +12 % | +10 to +11 % |
| d1_canals_07 | 20.8 -> 22.1 % (+5 to +8 %; inside that map's own 7.8 % ground spread) | +8 to +9 % | +9 % |

Reading the sign: "+" is how much more the player sees in the build WITHOUT hints, so it is what the hints save. The grid spread (the same build at 2 or 3 grid positions) is 0.2 to 8 % on these maps (the largest, d3_citadel_03 ground, is 8.2 %); the stripped-vs-hinted gap is 15 to 22 % on prison_01 and canals_11 and 7 to 12 % on citadel_03 and canals_06, in the same direction at every position. canals_07's ground figure is the one place the gap does not clear the spread (props and triangles do).

So by the second branch of the rule: **hints do buy more than noise on some maps, so a design for an opt-in pre-BSP corner-hint pass is worth writing** (the eval's recommended shape: synthesise hint brushes at concave corners of structural geometry, reuse the existing hint-split path, compare one-to-one with the hand hints). Do not park #99 on this evidence. Acceptance for any design, by the same sweep: match or beat the hand hints on d2_prison_01, d1_canals_11, d3_citadel_03, d1_canals_06, d1_canals_07, and change nothing measurable on the seven that show no effect.

Things the numbers say that shape the design:
- The effect follows the map, not the hint count. d1_trainstation_05 (81 hint sides) and d3_c17_01 (79) lose nothing when stripped; d1_canals_11 (18 sides) loses 19 %. d1_trainstation_04 and _05 see 83 to 91 % of the floor whatever the hints do, which is the likely reason they show nothing (nothing left to occlude, as on fightspace in `docs/vbsp_block_grid.md`). Why the other no-effect maps (d1_canals_08, d1_eli_01, d2_prison_06, _07, _08, d3_c17_01) show nothing, and why the five gaining maps do, was not examined: the maps were not classified indoor or outdoor and no hint was looked at in 3D.
- `-hintprotect` changes nothing beyond noise on any map (hinted build, 1024: ground and props within -1.9 to +3.1 %, most 0.0). The stock gate already honours the hints that matter here, so the #94 question does not hide extra headroom.
- Stripped builds have fewer clusters on every map (d2_prison_01 1108 -> 495, d3_citadel_03 517 -> 345, d1_canals_11 1126 -> 969): hints cost clusters. Vis time was not judged (single runs on a shared box; the vvis column is in the tables only for completeness).
- Headroom here is what hand hints buy where a mapper placed them. It does not measure what automatic hints could add on a map with none (about half the 78 maps have no hint solid at all). An auto pass can only be judged by running it.

## What was run

- `--strip-hints` in `.agents/scripts/blockgrid_sweep.py`: removes every compiled solid (world, or inside any entity) whose sides are all tools/toolshint or tools/toolsskip (case-insensitive), counts them, fails a map with no solid that has a toolshint side, records the flag in `settings()` so `--reuse` keys on it.
- Two decisions the brief did not spell out, both from reading VBSP:
  - Solids under a VMF `hidden` block are not compiled (VBSP registers no handler for the chunk, `src/public/chunkfile.cpp` HandleChunk skips it), so they are neither stripped nor counted. The scout's per-map "hint sides" counts include them: d2_prison_01 has 135 hint sides in the file but 57 compiled; fightspace3_unittest has 48 but 47 are under `world/hidden` and the 48th is on a solid that also has another material, so it has **no compiled hint brush** (see unverified).
  - A brush of toolsskip alone is not a hint (VBSP gives hint and skip sides no contents, map.cpp:2758, and SelectSplitSide never chooses a skip side, brushbsp.cpp:903). It is removed with the hint brushes (the brief's rule) but counted apart (`skip_only`), and a map where the only removals are skip-only brushes is an error. This matters: d1_trainstation_03 has 36 all-skip solids and no hint at all, d3_c17_13 has 54 skip-only solids and 3 hint sides. A brush entity left empty by the removal is dropped (`entities`: d1_trainstation_04 2, d2_prison_08 1). Solids with a hint side next to another material are kept and counted (`mixed`): 0 on all 13 measured maps, so no hint survived in a stripped build.
- Per map and condition, exact vvis flow (no `--vis`), `-game "E:/Steam/steamapps/common/Source SDK Base 2013 Multiplayer/hl2mp"`, VMFs from `E:/legoj/Documents/SourceModding/HL2-MapPack`, outputs in `C:/Users/legoj/AppData/Local/Temp/claude/s/588920680145/scratchpad/issue99/{hinted,stripped}/<map>/<variant>/` (BSP, PRT, logs, result.json, and for stripped the stripped VMF).
  - hinted: variants `1024=`, `1024o=-blockoffset 512 512` (VBSP needs both offsets; the eval's one-number form would eat the map name), `hp=-hintprotect`.
  - stripped (`--strip-hints`): `1024=`, `1024o=-blockoffset 512 512`.
  - third position `1024p=-blockoffset 256 768`, hinted and stripped, on the four maps with the largest effect (d1_canals_11, d2_prison_01, d3_citadel_03, d1_canals_07).
- Maps: the eval's seven (d2_prison_01, d1_trainstation_05, d3_c17_01, d2_prison_06, d2_prison_08, d1_canals_08, d1_eli_01) all have compiled hints (17, 16, 14, 5, 6, 5, 9 hint solids in that order), plus d1_canals_06, d1_canals_07, d1_canals_11, d3_citadel_03, d2_prison_07, d1_trainstation_04 (13 in all, chosen for hint count and for exact-vvis cost).
- Checks of the stripping itself: (1) a synthetic VMF (upper-case material names, hint plus skip sides, a skip-only brush, hint plus brick side, skip plus brick side, a displacement-style nested block with braces in a value, a hidden hint solid, an entity holding only a hint solid, an entity holding a hint and a normal solid) strips to exactly the expected solids and counts; (2) an independent tab-indentation reader finds the same removed-solid counts as the tokenizer on 9 maps (d2_prison_01, d1_trainstation_05, d3_c17_01, d2_prison_06, d2_prison_08, d1_canals_08, d1_eli_01, d3_c17_13, d1_trainstation_03), and finds 0 all-hint solids and 0 direct toolshint sides left in every one of the 13 stripped VMFs; (3) d1_canals_08 stripped at 1024 compiled twice in two separate runs (a smoke run, then the sweep) with the same 1193 clusters and 23.15 % ground.

## Failures (reported, not fixed)

- d2_prison_07 at `-blockoffset 512 512`: vbsp rc=0 and no .prt, "MAP LEAKED" (`prop_static (1072 -3952 239.05) leaked`), in BOTH the hinted and the stripped build: the shifted grid leaks it, hints are not the cause. d2_prison_07 therefore has one position per condition.
- d1_canals_07 at `-blockoffset 256 768`: vbsp rc=1, "-blockoffset 256 768 leaves part of the map outside the grid", in both builds. canals_07 has two positions.
- No areaportal leak warnings, no vvis failures, no other compile failures.

## Summary per map (stripped vs hinted, paired by grid position)

Gains are listed per grid position in the order 1024 / 1024o / 1024p (where run). "Grid spread" is max over min of one build's value across its positions, the larger of the two builds. Class: "hints buy more than noise" = the gap in props, or in ground, is above both the measured spread and the 3 % noise figure of `docs/vbsp_block_grid.md` at every position.

| map | hint solids (sides) | positions | clusters hinted -> stripped (1024) | ground seen hinted -> stripped | ground gain | props gain | world tris gain | grid spread ground / props (larger of the two builds) | class |
|---|---|---|---|---|---|---|---|---|---|
| d1_canals_06 | 16 (18) | 2 | 1671 -> 1350 | 22.0 -> 23.8 % | +8.5 / +7.9 % | +7.9 / +11.7 % | +10.2 / +10.9 % | 1.7 / 5.0 % | hints buy more than noise |
| d1_canals_07 | 12 (22) | 2 | 1229 -> 1081 | 20.8 -> 22.1 % | +5.4 / +7.7 % | +8.7 / +7.6 % | +9.0 / +9.3 % | 7.8 / 4.1 % | hints buy more than noise |
| d1_canals_08 | 5 (28) | 2 | 1232 -> 1193 | 22.8 -> 23.2 % | +2.2 / +0.8 % | +0.7 / +0.9 % | +1.7 / +1.7 % | 1.4 / 0.2 % | within noise |
| d1_canals_11 | 8 (18) | 3 | 1126 -> 969 | 26.9 -> 32.1 % | +19.9 / +18.5 / +19.3 % | +20.3 / +17.8 / +17.1 % | +25.0 / +19.7 / +19.8 % | 1.9 / 1.8 % | hints buy more than noise |
| d1_eli_01 | 9 (29) | 2 | 1420 -> 1323 | 28.1 -> 28.1 % | +0.0 / +0.0 % | +0.6 / +0.7 % | +1.3 / +0.9 % | 1.2 / 3.5 % | within noise |
| d1_trainstation_04 | 6 (21) | 2 | 375 -> 346 | 90.2 -> 90.9 % | +0.8 / +0.7 % | +0.0 / -0.4 % | -0.4 / -0.5 % | 1.3 / 1.3 % | within noise |
| d1_trainstation_05 | 16 (81) | 2 | 1436 -> 1395 | 83.0 -> 83.0 % | +0.0 / +0.0 % | +0.0 / +0.0 % | +0.2 / +0.2 % | 0.0 / 4.8 % | within noise |
| d2_prison_01 | 17 (57) | 3 | 1108 -> 495 | 66.4 -> 77.1 % | +15.3 / +17.4 / +16.0 % | +20.5 / +21.4 / +22.0 % | +18.3 / +17.6 / +18.5 % | 4.1 / 1.8 % | hints buy more than noise |
| d2_prison_06 | 5 (20) | 2 | 1477 -> 1420 | 21.4 -> 21.4 % | -0.1 / +0.0 % | -0.3 / -0.3 % | -0.1 / -0.0 % | 0.2 / 4.1 % | within noise |
| d2_prison_07 | 3 (18) | 1 | 1191 -> 1181 | 12.7 -> 12.7 % | +0.0 % | +0.1 % | +0.5 % | nan / nan % | one position |
| d2_prison_08 | 6 (36) | 2 | 1015 -> 916 | 16.6 -> 16.5 % | -1.3 / -0.1 % | +0.0 / +0.0 % | -0.8 / -0.6 % | 2.1 / 2.6 % | within noise |
| d3_c17_01 | 14 (79) | 2 | 611 -> 535 | 19.9 -> 20.0 % | +1.3 / -0.5 % | -1.2 / +0.4 % | +0.7 / -2.7 % | 1.2 / 2.4 % | within noise |
| d3_citadel_03 | 15 (15) | 3 | 517 -> 345 | 31.5 -> 34.4 % | +8.7 / +7.4 / +12.5 % | +7.7 / +6.9 / +12.0 % | +10.4 / +9.6 / +15.0 % | 8.2 / 4.0 % | hints buy more than noise |


## Per-map numbers

Floor-weighted pvs_cost.py numbers for a viewpoint uniform over the floor: ground seen %, props in view (expected static props in the PVS), world tris in view (expected world triangles in the PVS), map tris (world triangles in the whole map). `hp` is the hinted build with `-hintprotect`.

### d1_canals_06
hint solids stripped 16 (18 hint sides), skip-only 2, emptied entities 0, mixed kept 0
| build | grid | clusters | ground seen % | props in view | world tris in view | map tris | vvis s | notes |
|---|---|---|---|---|---|---|---|---|
| hinted | 1024 | 1671 | 21.84 | 109.9 | 3781 | 44175 | 67 |  |
| stripped | 1024 | 1350 | 23.70 | 118.6 | 4166 | 44331 | 65 |  |
| hinted | 1024o | 1138 | 22.22 | 111.5 | 3793 | 43384 | 47 |  |
| stripped | 1024o | 890 | 23.98 | 124.5 | 4205 | 43520 | 26 |  |
| hinted | hp | 1621 | 21.86 | 110.0 | 3767 | 44122 | 60 |  |

### d1_canals_07
hint solids stripped 12 (22 hint sides), skip-only 0, emptied entities 0, mixed kept 0
| build | grid | clusters | ground seen % | props in view | world tris in view | map tris | vvis s | notes |
|---|---|---|---|---|---|---|---|---|
| hinted | 1024 | 1229 | 21.58 | 91.7 | 4033 | 48634 | 53 |  |
| stripped | 1024 | 1081 | 22.74 | 99.7 | 4394 | 48631 | 25 |  |
| hinted | 1024o | 1430 | 20.01 | 89.0 | 4001 | 49501 | 48 |  |
| stripped | 1024o | 1302 | 21.55 | 95.8 | 4373 | 49528 | 30 |  |
| hinted | 1024p | FAILED: vbsp rc=1, no .prt (leak?) | | | | | | |
| stripped | 1024p | FAILED: vbsp rc=1, no .prt (leak?) | | | | | | |
| hinted | hp | 1150 | 21.76 | 90.6 | 4039 | 47876 | 39 |  |

### d1_canals_08
hint solids stripped 5 (28 hint sides), skip-only 0, emptied entities 0, mixed kept 0
| build | grid | clusters | ground seen % | props in view | world tris in view | map tris | vvis s | notes |
|---|---|---|---|---|---|---|---|---|
| hinted | 1024 | 1232 | 22.66 | 85.0 | 4992 | 34198 | 52 |  |
| stripped | 1024 | 1193 | 23.15 | 85.6 | 5078 | 34200 | 43 |  |
| hinted | 1024o | 1130 | 22.98 | 84.8 | 5134 | 34154 | 64 |  |
| stripped | 1024o | 1089 | 23.17 | 85.6 | 5219 | 34231 | 54 |  |
| hinted | hp | 1232 | 22.66 | 85.0 | 4992 | 34198 | 57 |  |

### d1_canals_11
hint solids stripped 8 (18 hint sides), skip-only 0, emptied entities 0, mixed kept 0
| build | grid | clusters | ground seen % | props in view | world tris in view | map tris | vvis s | notes |
|---|---|---|---|---|---|---|---|---|
| hinted | 1024 | 1126 | 26.95 | 62.1 | 3683 | 50066 | 43 |  |
| stripped | 1024 | 969 | 32.32 | 74.7 | 4604 | 49962 | 25 |  |
| hinted | 1024o | 1105 | 26.77 | 62.9 | 3855 | 50232 | 46 |  |
| stripped | 1024o | 942 | 31.73 | 74.1 | 4614 | 50048 | 32 |  |
| hinted | 1024p | 1274 | 27.07 | 63.2 | 3928 | 50605 | 36 |  |
| stripped | 1024p | 1081 | 32.29 | 74.0 | 4707 | 50428 | 25 |  |
| hinted | hp | 1128 | 26.91 | 62.1 | 3690 | 50145 | 26 |  |

### d1_eli_01
hint solids stripped 9 (29 hint sides), skip-only 0, emptied entities 0, mixed kept 0
| build | grid | clusters | ground seen % | props in view | world tris in view | map tris | vvis s | notes |
|---|---|---|---|---|---|---|---|---|
| hinted | 1024 | 1420 | 27.93 | 53.8 | 2441 | 27637 | 148 |  |
| stripped | 1024 | 1323 | 27.94 | 54.1 | 2472 | 27439 | 81 |  |
| hinted | 1024o | 1596 | 28.27 | 55.6 | 2587 | 28113 | 234 |  |
| stripped | 1024o | 1520 | 28.27 | 56.0 | 2610 | 28016 | 252 |  |
| hinted | hp | 1464 | 27.94 | 53.8 | 2438 | 27882 | 120 |  |

### d1_trainstation_04
hint solids stripped 6 (21 hint sides), skip-only 2, emptied entities 2, mixed kept 0
| build | grid | clusters | ground seen % | props in view | world tris in view | map tris | vvis s | notes |
|---|---|---|---|---|---|---|---|---|
| hinted | 1024 | 375 | 89.63 | 119.4 | 12066 | 16340 | 27 |  |
| stripped | 1024 | 346 | 90.38 | 119.4 | 12017 | 16109 | 39 |  |
| hinted | 1024o | 459 | 90.80 | 121.0 | 12433 | 16626 | 42 |  |
| stripped | 1024o | 417 | 91.47 | 120.5 | 12368 | 16543 | 54 |  |
| hinted | hp | 373 | 89.61 | 119.4 | 12146 | 16449 | 26 |  |

### d1_trainstation_05
hint solids stripped 16 (81 hint sides), skip-only 0, emptied entities 0, mixed kept 0
| build | grid | clusters | ground seen % | props in view | world tris in view | map tris | vvis s | notes |
|---|---|---|---|---|---|---|---|---|
| hinted | 1024 | 1436 | 83.04 | 10.4 | 1124 | 21555 | 37 |  |
| stripped | 1024 | 1395 | 83.04 | 10.4 | 1127 | 21607 | 30 |  |
| hinted | 1024o | 1491 | 83.03 | 10.9 | 1074 | 21934 | 46 |  |
| stripped | 1024o | 1414 | 83.03 | 10.9 | 1076 | 21938 | 26 |  |
| hinted | hp | 1432 | 83.04 | 10.4 | 1124 | 21568 | 43 |  |

### d2_prison_01
hint solids stripped 17 (57 hint sides), skip-only 0, emptied entities 0, mixed kept 0
| build | grid | clusters | ground seen % | props in view | world tris in view | map tris | vvis s | notes |
|---|---|---|---|---|---|---|---|---|
| hinted | 1024 | 1108 | 65.16 | 55.5 | 4398 | 10522 | 140 |  |
| stripped | 1024 | 495 | 75.16 | 66.9 | 5205 | 10362 | 33 |  |
| hinted | 1024o | 1104 | 66.53 | 56.0 | 4412 | 10576 | 101 |  |
| stripped | 1024o | 484 | 78.08 | 68.0 | 5186 | 10377 | 23 |  |
| hinted | 1024p | 1117 | 67.40 | 55.8 | 4506 | 10697 | 90 |  |
| stripped | 1024p | 480 | 78.21 | 68.1 | 5340 | 10464 | 27 |  |
| hinted | hp | 1126 | 63.92 | 54.7 | 4358 | 10862 | 99 |  |

### d2_prison_06
hint solids stripped 5 (20 hint sides), skip-only 2, emptied entities 0, mixed kept 0
| build | grid | clusters | ground seen % | props in view | world tris in view | map tris | vvis s | notes |
|---|---|---|---|---|---|---|---|---|
| hinted | 1024 | 1477 | 21.38 | 31.7 | 2715 | 26609 | 32 |  |
| stripped | 1024 | 1420 | 21.36 | 31.6 | 2711 | 26526 | 49 |  |
| hinted | 1024o | 1417 | 21.34 | 33.0 | 2780 | 26666 | 24 |  |
| stripped | 1024o | 1375 | 21.34 | 32.9 | 2779 | 26604 | 42 |  |
| hinted | hp | 1520 | 21.34 | 31.7 | 2720 | 26810 | 27 |  |

### d2_prison_07
hint solids stripped 3 (18 hint sides), skip-only 0, emptied entities 0, mixed kept 0
| build | grid | clusters | ground seen % | props in view | world tris in view | map tris | vvis s | notes |
|---|---|---|---|---|---|---|---|---|
| hinted | 1024 | 1191 | 12.73 | 70.8 | 3269 | 26730 | 28 |  |
| stripped | 1024 | 1181 | 12.73 | 70.9 | 3286 | 26726 | 46 |  |
| hinted | 1024o | FAILED: vbsp rc=0, no .prt (leak?) | | | | | | |
| stripped | 1024o | FAILED: vbsp rc=0, no .prt (leak?) | | | | | | |
| hinted | hp | 1191 | 12.73 | 70.8 | 3269 | 26730 | 34 |  |

### d2_prison_08
hint solids stripped 6 (36 hint sides), skip-only 0, emptied entities 1, mixed kept 0
| build | grid | clusters | ground seen % | props in view | world tris in view | map tris | vvis s | notes |
|---|---|---|---|---|---|---|---|---|
| hinted | 1024 | 1015 | 16.75 | 24.1 | 2637 | 17318 | 67 |  |
| stripped | 1024 | 916 | 16.53 | 24.1 | 2615 | 17222 | 67 |  |
| hinted | 1024o | 960 | 16.40 | 23.5 | 2605 | 17057 | 89 |  |
| stripped | 1024o | 886 | 16.38 | 23.5 | 2589 | 16961 | 86 |  |
| hinted | hp | 1005 | 16.74 | 24.1 | 2644 | 17395 | 50 |  |

### d3_c17_01
hint solids stripped 14 (79 hint sides), skip-only 0, emptied entities 0, mixed kept 0
| build | grid | clusters | ground seen % | props in view | world tris in view | map tris | vvis s | notes |
|---|---|---|---|---|---|---|---|---|
| hinted | 1024 | 611 | 19.76 | 25.4 | 2546 | 10742 | 26 |  |
| stripped | 1024 | 535 | 20.02 | 25.1 | 2564 | 10720 | 25 |  |
| hinted | 1024o | 642 | 19.99 | 24.8 | 2678 | 10755 | 23 |  |
| stripped | 1024o | 583 | 19.89 | 24.9 | 2607 | 10787 | 25 |  |
| hinted | hp | 561 | 20.16 | 26.2 | 2593 | 10728 | 19 |  |

### d3_citadel_03
hint solids stripped 15 (15 hint sides), skip-only 9, emptied entities 0, mixed kept 0
| build | grid | clusters | ground seen % | props in view | world tris in view | map tris | vvis s | notes |
|---|---|---|---|---|---|---|---|---|
| hinted | 1024 | 517 | 31.60 | 62.2 | 14161 | 57297 | 6 |  |
| stripped | 1024 | 345 | 34.34 | 67.0 | 15638 | 57033 | 16 |  |
| hinted | 1024o | 523 | 32.62 | 62.3 | 14381 | 56754 | 13 |  |
| stripped | 1024o | 347 | 35.04 | 66.6 | 15757 | 56537 | 10 |  |
| hinted | 1024p | 518 | 30.16 | 59.9 | 13813 | 57960 | 10 |  |
| stripped | 1024p | 349 | 33.93 | 67.1 | 15890 | 57869 | 14 |  |
| hinted | hp | 500 | 31.84 | 62.7 | 14485 | 57902 | 9 |  |


## Hint effect (stripped vs hinted, paired by grid position; + = the player sees more without hints)
| map | metric | per grid position (1024 / 1024o / 1024p) | mean | grid spread hinted | grid spread stripped | hintprotect vs hinted (1024) | verdict |
|---|---|---|---|---|---|---|---|
| d1_canals_06 | ground | +8.5 / +7.9 | +8.2 % | 1.7 % | 1.2 % | +0.1 % | CLEAR (all positions beyond 3.0 %) |
| d1_canals_06 | props | +7.9 / +11.7 | +9.8 % | 1.5 % | 5.0 % | +0.1 % | CLEAR (all positions beyond 5.0 %) |
| d1_canals_06 | tris | +10.2 / +10.9 | +10.5 % | 0.3 % | 1.0 % | -0.4 % | CLEAR (all positions beyond 3.0 %) |
| d1_canals_07 | ground | +5.4 / +7.7 | +6.5 % | 7.8 % | 5.5 % | +0.8 % | within noise (7.8 %) |
| d1_canals_07 | props | +8.7 / +7.6 | +8.2 % | 3.0 % | 4.1 % | -1.2 % | CLEAR (all positions beyond 4.1 %) |
| d1_canals_07 | tris | +9.0 / +9.3 | +9.1 % | 0.8 % | 0.5 % | +0.2 % | CLEAR (all positions beyond 3.0 %) |
| d1_canals_08 | ground | +2.2 / +0.8 | +1.5 % | 1.4 % | 0.1 % | +0.0 % | within noise (3.0 %) |
| d1_canals_08 | props | +0.7 / +0.9 | +0.8 % | 0.2 % | 0.0 % | +0.0 % | within noise (3.0 %) |
| d1_canals_08 | tris | +1.7 / +1.7 | +1.7 % | 2.8 % | 2.8 % | +0.0 % | within noise (3.0 %) |
| d1_canals_11 | ground | +19.9 / +18.5 / +19.3 | +19.2 % | 1.1 % | 1.9 % | -0.1 % | CLEAR (all positions beyond 3.0 %) |
| d1_canals_11 | props | +20.3 / +17.8 / +17.1 | +18.4 % | 1.8 % | 0.9 % | +0.0 % | CLEAR (all positions beyond 3.0 %) |
| d1_canals_11 | tris | +25.0 / +19.7 / +19.8 | +21.4 % | 6.6 % | 2.2 % | +0.2 % | CLEAR (all positions beyond 6.6 %) |
| d1_eli_01 | ground | +0.0 / +0.0 | +0.0 % | 1.2 % | 1.2 % | +0.0 % | within noise (3.0 %) |
| d1_eli_01 | props | +0.6 / +0.7 | +0.6 % | 3.3 % | 3.5 % | +0.0 % | within noise (3.5 %) |
| d1_eli_01 | tris | +1.3 / +0.9 | +1.1 % | 6.0 % | 5.6 % | -0.1 % | within noise (6.0 %) |
| d1_trainstation_04 | ground | +0.8 / +0.7 | +0.8 % | 1.3 % | 1.2 % | -0.0 % | within noise (3.0 %) |
| d1_trainstation_04 | props | +0.0 / -0.4 | -0.2 % | 1.3 % | 0.9 % | +0.0 % | within noise (3.0 %) |
| d1_trainstation_04 | tris | -0.4 / -0.5 | -0.5 % | 3.0 % | 2.9 % | +0.7 % | within noise (3.0 %) |
| d1_trainstation_05 | ground | +0.0 / +0.0 | +0.0 % | 0.0 % | 0.0 % | +0.0 % | within noise (3.0 %) |
| d1_trainstation_05 | props | +0.0 / +0.0 | +0.0 % | 4.8 % | 4.8 % | +0.0 % | within noise (4.8 %) |
| d1_trainstation_05 | tris | +0.2 / +0.2 | +0.2 % | 4.7 % | 4.7 % | +0.0 % | within noise (4.7 %) |
| d2_prison_01 | ground | +15.3 / +17.4 / +16.0 | +16.3 % | 3.4 % | 4.1 % | -1.9 % | CLEAR (all positions beyond 4.1 %) |
| d2_prison_01 | props | +20.5 / +21.4 / +22.0 | +21.3 % | 0.9 % | 1.8 % | -1.4 % | CLEAR (all positions beyond 3.0 %) |
| d2_prison_01 | tris | +18.3 / +17.6 / +18.5 | +18.1 % | 2.4 % | 3.0 % | -0.9 % | CLEAR (all positions beyond 3.0 %) |
| d2_prison_06 | ground | -0.1 / +0.0 | -0.0 % | 0.2 % | 0.1 % | -0.2 % | within noise (3.0 %) |
| d2_prison_06 | props | -0.3 / -0.3 | -0.3 % | 4.1 % | 4.1 % | +0.0 % | within noise (4.1 %) |
| d2_prison_06 | tris | -0.1 / -0.0 | -0.1 % | 2.4 % | 2.5 % | +0.2 % | within noise (3.0 %) |
| d2_prison_07 | ground | +0.0 | +0.0 % | - | - | +0.0 % | one position |
| d2_prison_07 | props | +0.1 | +0.1 % | - | - | +0.0 % | one position |
| d2_prison_07 | tris | +0.5 | +0.5 % | - | - | +0.0 % | one position |
| d2_prison_08 | ground | -1.3 / -0.1 | -0.7 % | 2.1 % | 0.9 % | -0.1 % | within noise (3.0 %) |
| d2_prison_08 | props | +0.0 / +0.0 | +0.0 % | 2.6 % | 2.6 % | +0.0 % | within noise (3.0 %) |
| d2_prison_08 | tris | -0.8 / -0.6 | -0.7 % | 1.2 % | 1.0 % | +0.3 % | within noise (3.0 %) |
| d3_c17_01 | ground | +1.3 / -0.5 | +0.4 % | 1.2 % | 0.7 % | +2.0 % | within noise (3.0 %) |
| d3_c17_01 | props | -1.2 / +0.4 | -0.4 % | 2.4 % | 0.8 % | +3.1 % | within noise (3.0 %) |
| d3_c17_01 | tris | +0.7 / -2.7 | -1.0 % | 5.2 % | 1.7 % | +1.8 % | within noise (5.2 %) |
| d3_citadel_03 | ground | +8.7 / +7.4 / +12.5 | +9.5 % | 8.2 % | 3.3 % | +0.8 % | mixed (noise 8.2 %) |
| d3_citadel_03 | props | +7.7 / +6.9 / +12.0 | +8.8 % | 4.0 % | 0.8 % | +0.8 % | CLEAR (all positions beyond 4.0 %) |
| d3_citadel_03 | tris | +10.4 / +9.6 / +15.0 | +11.6 % | 4.1 % | 1.6 % | +2.3 % | CLEAR (all positions beyond 4.1 %) |


## Unverified (not run, or not shown)

- **fightspace3_unittest under `--vis=-mergeflow`: not run.** Its VMF has no compiled hint brush (47 of 48 hint sides are under `world/hidden`, which VBSP skips; the 48th is on a solid with another material), so `--strip-hints` would exit with the "no hint brush found" error and there is nothing to compare. A fightspace without its hints cannot be made from this VMF; the hidden hint brushes would have to be un-hidden first, which measures a different thing.
- **d2_coast_11 (5 hint solids, 30 sides) not run**: exact vvis took about 1015 s at 1024 in the block-grid work, and the plan would need five such compiles; `-mergeflow` on it would be a different flow from the other 13 maps.
- **Not run**: the other 22 maps that have a hint solid (36 of the 78 VMFs have one; the other 42 have none) (d1_canals_13, d1_canals_10, d3_citadel_04 with 11 hint solids, d1_canals_09, d1_canals_12, d1_canals_01, d1_canals_05, d1_eli_02, d2_prison_03, d2_prison_05, d3_breen_01, d1_trainstation_06, d3_c17_09, d3_c17_13, d1_town_01 and the maps with one hint solid). 13 maps measured, 5 of them with a clear effect; the share of Valve's maps where hints matter is not established by this sample (it favours maps with many hints).
- Grid spread comes from 2 positions (10 maps) or 3 positions (d1_canals_11, d2_prison_01, d3_citadel_03) per build, 1 on d2_prison_07; the figure is a range of two or three samples, not a distribution. d3_citadel_03's ground (8.2 % spread against a +7 to +12.5 % gap) is the closest call among the five.
- `-hintprotect` was run on the hinted build at the stock grid position only, and not on stripped builds (no hint is left there to protect).
- Nothing was looked at in game. The floor model counts roofs and ground outside the playable area (`docs/vbsp_block_grid.md`); a viewpoint model on bspwalk's reachable space was not used. Exact flow only.
- vvis seconds are in the tables but not judged: single runs on a shared box (two to four of my own sweep processes ran side by side, on top of other agents' load).
- That the stripped-vs-hinted gap measures what an automatic pass could win: it measures what Valve's hints win. It says nothing about maps with no hints, and the same cuts removed with the hints could also move cluster boundaries in ways the 3 % grid noise does not cover (d2_prison_01 and d1_canals_11 are 5 to 7 times the 3 % figure, so their verdict does not turn on it; d3_citadel_03, d1_canals_06 and d1_canals_07 are 2 to 4 times and are the ones to re-check when the corner-hint pass exists).
- The `docs/HANDOFF.md` delegation line and any comment on #99 were not written (not part of this task).
