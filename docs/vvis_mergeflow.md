# vvis -mergeflow against the default flow

`vvis_optix -mergeflow` (`src/utils/vvis/mergeflow.cpp`, #88) keeps at most N (source, pass) window states per portal and merges the rest into convex hulls, so it runs in polynomial time. Each merged state is a superset of what went into it and every separating plane of a superset also separates its subsets, so in exact arithmetic it loses no straight sight line through a portal chain. It is still not a superset of the default flow's result: `ClipToSeperators` is not monotone. A sliver window gives degenerate separating planes, which are skipped, so it leaves the target unclipped, while a fatter window that contains it clips the target away. Where the default flow walks a chain through such a sliver it can keep a pair that the merge flow, holding the fatter window, drops. Such a pair is slack in the default flow, not a sight line the merge flow lost, unless a line actually runs through the chain.

## #189: every pair the two flows disagree on (2026-11-29, master a6fe79f0)

Default flow against `-mergeflow` (4 states), no `-occluders`, `-game <SDK Base 2013 MP>/hl2mp`, `vvis_pvs_compare.py`. Pairs are unordered cluster pairs; times are the flow line of one run on the shared box.

| map | clusters | merge gains | merge drops | default flow | merge flow |
|---|---|---|---|---|---|
| d1_trainstation_02_hrcs | 1,011 | 211 | 1 (457-635) | 85.7 s | 5.6 s |
| d1_trainstation_03 | 1,010 | 270 | 0 | 15.1 s | 2.7 s |
| d2_coast_11 | 1,277 | 292 | 0 | 409.6 s | 10.4 s |
| fightspace3_unittest | 411 | 196 | 0 | 1,136.3 s | 31.9 s |

The one dropped pair, 457-635 on d1_trainstation_02_hrcs (the default flow keeps it in both rows), is not a sight line:

- Sampled segments (`vvis_occluder_check.py` with `--occ` the merge run and no dump): against solid leaves only (`--structure-only`, what a portal flow must keep, detail ignored) 17,689 segments at `--samples 200` and 70,756 at `--samples 400` with seeds 2 and 3; against solid leaves and the opaque drawn faces 17,689 at `--samples 200`. No clear segment.
- The default flow's chains (`vvis_optix -trace 457 635` and `-trace 635 457`, then `vvis_chain_line.py`): both run 457, 438, 444, 435, 436, 500, 362, 361, 359, 357, 354, 352, 348, 265, 260, 261, 154, 635 (17 portals, file order 1597 1598 1573 1576 1581 1344 1343 1339 1335 1325 1321 1308 1044 1027 1028 627 624). No line passes through all 17 (none through any point of a 60-step grid on portal 1597, the smallest). Lines pass with about a unit to spare through portals 0..15 (best t 1.03) and through 3..16 (best t 0.88), but none through 2..16: the lines that get through the near end (portal 1573, 435-444) all miss the last portal, 154-635, a 37-unit strip under the ceiling (cluster 635 is z 347 to 384). The chain traced from 635 is the same 17 portals in reverse and gives the same answer mirrored. Its pass windings reach 457 through a window of 0.0008 square units at step 14 (three points within 0.03 of each other on the edge where portals 435-444 and 438-444 meet): the sliver case above.
- Which part of the merge flow drops it, measured with temporary switches (not committed): with `-mergestates 1` the pair is kept; with 2, 8, 16, 64 and 256 states it is dropped, so it is not the merging. Turning off only the skip of an arrival that an existing state already contains (`Contains` within `CONTAIN_EPS`) brings it back at 4 states (406 pairs gained instead of 211, 30.5 s instead of 5.6 s) and at 256; turning off only the removal of states that a new arrival contains does not. So the merge flow drops the pair because it flows the containing window and skips the sliver inside it, which is the non-monotone clip, not a lost line.

No code change: nothing the merge flow drops on these maps has a sight line, and "fixing" it would mean flowing contained slivers too, which costs 5x on trainstation_02 to keep slack. The merge flow's 196 to 292 extra pairs per map are its known over-inclusion (#88).

## Checking a future disagreement

1. `vvis_pvs_compare.py --run def=<bin> --run merge=<bin>,-mergeflow --max-pairs 100000` lists the pairs each flow has alone.
2. `vvis_occluder_check.py --base DEF.bsp --occ MERGE.bsp --game <dir> --structure-only --samples 200` (and once without `--structure-only`) samples segments for every pair the merge run drops. A clear segment is a real loss.
3. For a pair with no clear segment, `vvis_optix -game <dir> -trace A B MAP` and `vvis_chain_line.py --prt MAP.prt --lin MAP.lin --bsp MAP.bsp --start A` say whether a line passes through the default flow's chain. The prefixes and suffixes show where the chain closes.
