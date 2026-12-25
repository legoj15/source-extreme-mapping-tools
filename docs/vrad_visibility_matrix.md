# VRAD's visibility matrix on the GPU (#204)

The matrix decides which patches exchange light: for every leaf patch (shooter) a walk down the patch trees of
the faces in its PVS picks receivers, one ray per pair says whether they see each other, and `MakeTransfer` turns a
visible pair into a weight. `MakeScales` normalises a patch's list. Code: `src/utils/vrad/vismat.cpp`, `vrad.cpp`.

## Where the time went (build 2913f175, 5950X, RTX 3090, `-cuda`)

Owner's preset, d1_trainstation_02_hrcs, one pass: 2.44 M patches, 5.69 G rays, 1.41 G transfers (10.5 GB), 75.7 s.

| Part | Cost | Runs on |
|---|---|---|
| Walk plus writing 44 bytes per ray | 676 CPU-s (about 21 s of wall on 32 threads) | every thread |
| `TraceBatch`, under one lock | 70.4 s of wall: copy in 29.5, copy out 1.6, round trip and the rest 39.3 | one thread at a time |
| `MakeTransfer`, `MakeScales` | about 410 CPU-s (about 13 s) | every thread |

Each ray moves 36 bytes up and 20 down for one yes or no.

## What can be exact

The owner requires the same transfers, not close ones. Read from the compiled code (MSVC, `/fp:fast`, AVX2):

- The ray: `d = p2 - p1`, `len = sqrt(fma(d.z, d.z, fma(d.y, d.y, d.x * d.x)))`, `d * (1 / len)`. Correctly rounded
  operations only, so a kernel with explicit `fmaf` makes the same bits.
- The walk's two tests: the same `fma` chain, compared in double. Also reproducible on either side.
- The form factor: `VectorNormalize` is `rsqrtss` plus one Newton step. The estimate differs between CPU makers and has no
  GPU counterpart. **Not reproducible on the device.**

## The options

- **(a) Rays made on the device from patch indices.** 8 bytes up, 1 down. The lock goes (a stream and buffers per worker).
  Host copy and most of the bus traffic go. The walk, the form factors and the list order stay on the host, so the
  transfers are the same by construction. Bound: the larger of the launches and (walk + transfers) over the cores.
- **(b) Walk, trace and form factors on the device.** No host bound, and the lists could stay in VRAM. But the form
  factors change in their last bits, and pairs near `TRANSFER_EPSILON` come and go; the lists also need a count and a
  second pass (or a sort) to keep their order, which the bounce sums depend on; and 10.5 GB of lists beside the scene
  makes the batching depend on free VRAM.

**Chosen: (a), with the host walk made cheap.** The walk reads `CPatch`, about 300 bytes a node of which it needs 48, and
is mostly cache misses. A packed node array fixes that without touching the arithmetic. The walk alone could still move
to the device later (it is exact there); (b)'s form factors cannot.

### As built

- `vismat.cpp` walks `GPUVisPatch` (48 bytes) and writes pairs into a slot's pinned buffer, a million at a time;
  `RayTraceOptiX::TraceVisSlot` returns a byte per pair. The rays come from `__raygen__patch_visibility`.
- One slot per worker, each with its own `OptixPipeline`: OptiX does not support concurrent launches of one pipeline.
  Creating them costs about 10 ms a slot.
- `VRAD_VIS_SLOTS=N` (environment) allows at most N slots; 0 makes the rays on the host and traces them with
  `TraceBatch`, which is also the fallback when memory is short. The digest must not depend on it.
- The slots' kernel stops at the first hit; `TraceBatch` finds the nearest and calls a hit at exactly the ray's end
  visible. Only such a hit could tell them apart: none in the rays of d1_trainstation_02_hrcs, d2_coast_11 and
  supersampling_indoors (counted once with a temporary counter).
- A CUDA or OptiX failure while tracing stops the compile, on either path. One while the slots are made means fewer
  slots.
- A worker takes 32 patches of a cluster at a time. With whole clusters a map with a few heavy ones ended with most
  workers idle.

## `-both`

The launcher loads the DLL twice, once for LDR and once for HDR, and each pass makes its own patches and ray scene.
The two are not always equal: `lights.rad` lines can start with `ldr:` or `hdr:`, `noshadow` and `forcetextureshadow`
among them, which changes the ray scene, and texlights steer the patch subdivision (with `-maxchop` over `-chop`). So
the HDR pass takes the LDR pass's transfer lists only when a fingerprint of everything they are made from is equal,
and otherwise builds its own.

- **Hand-over.** The lists are in a private Win32 heap, which outlives the DLL. `vrad_rtx.exe` exports a block
  (`vismat_reuse.h`) through which the LDR pass leaves the heap, a per-patch table in it and the fingerprint. Another
  host or an older launcher exports none: no reuse.
- **Fingerprint** (MD5, `vismat_reuse.cpp`). Per patch its position, plane, area, face, cluster, tree links and
  polygon; per face its patch roots, sky and displacement flags; the vis data and each cluster's leaves and faces; the
  ray scene (triangles, vertices, materials, kd tree, and with `-textureshadows` the alpha textures and UVs); `-cuda`,
  `-textureshadows`, the face cull flags and `-StaticPropBounce`. A new input of the matrix belongs in it.
- **Memory.** The lists are kept only when their own size of RAM is free and the LDR pass's peak
  commit is free beside them (a failed allocation there would change the light), else freed.
  `VRAD_NO_VIS_REUSE=1` never keeps them. Either changes the time, never the result. Kept lists stay in RAM through
  the HDR pass's direct lighting.

## Result (2026-12-25, RTX 3090, 5950X)

Owner's preset (`-both -final` with texture shadows and prop lighting), d1_trainstation_02_hrcs, builds in turn, no
other GPU job. Other processes (Godot, a compiler, one vvis on one core) took 1 to 21 of the 32 threads, most in the
first leg. All four lit BSPs are identical in every lump.

| Leg | Matrix, LDR + HDR | Whole run |
|---|---|---|
| before (2913f175), first (loaded) | 79.0 + 59.1 s | 369 s |
| after, first | 11.2 + 0.1 s | 202 s |
| before, second | 57.7 + 57.0 s | 303 s |
| after, second | 10.4 + 0.1 s | 197 s |

On the CPU path (no `-cuda`) the packed walk and the smaller work items help too: 58.5 to 9.6 s on
supersampling_indoors, fixtures only, on a loaded box.

With few slots the matrix can be slower than before (one slot: 11.8 to 23.6 s on supersampling_indoors), so a run
short of GPU memory pays in time, never in the result.

## Checking a change

`VRAD_TRANSFER_HASH=1` prints a digest of every transfer list, bit for bit and in order.
`.agents/scripts/vrad_transfer_check.py` compares it between builds on the suite's maps and on any BSP.

`allowBackface` of a shadow texture without `$nocull` was never set before #204 (it is hashed, so it had to be): it is
false now. Only the CPU tracer with `-textureshadows` and a face cull flag reads it.
