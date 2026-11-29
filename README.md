# Source Extreme Mapping Tools

A suite of modernization efforts, Python build pipelines, and hardware-accelerated drop-in replacements for the Source Engine's mapping tools (VBSP, VVIS, and VRAD). Designed to bring modern compilation speeds, robust CI/CD automated validation, and new micro-optimization workflows to Source Engine level design.

## The Toolchain

### 1. Lightmap Optimizer (`gui/lmoptimizer_gui.py` & `scripts/lmoptimizer.py`)
A Python-based toolkit and graphical interface that automates the micro-optimization of map lighting and performance.
- **Auto-Compile Mode:** An iterative build loop that automatically integrates VBSP, VVIS (`-fast` execution), and VRAD directly into the optimizer to rapidly test and shrink global lightmap scales.
- **Never-Visible Faces:** Walks every place a player can reach and finds the faces no player can ever see, then gives them the coarsest lightmap so they cost nothing. Emissive (texlight) faces are left alone.
- **Visibility Only:** Tick "Visibility only" in the optimizer window to get a copy of the map with the faces players can see and the faces nobody can see painted in two colours, so you can check the result in Hammer. It does not light the map or change any lightmap setting.
- **Python Automation API:** The backbone used for all automated map compilation, unit tests, and validation test harnesses in this repository.

### 2. VBSP LMO (`vbsp_lmo.exe`)
A patched version of the base VBSP engine geometry compiler.
- **Detail Sprite Support:** Retains detail sprites and correct alpha-blending logic on WorldVertexTransition (WVT) faces after patches.
- **Integration:** Hooks smoothly into the Lightmap Optimizer pipeline.
- **Detail brush report (`-reportdetail`):** Add this option to a VBSP compile to get a list of world brushes that may be costing visibility and could perhaps be made `func_detail`, with their brush ID and position. It only reports; it never changes your map.

### 3. VVIS (`vvis_optix.exe`)
A faster visibility compiler. It runs on the CPU; no graphics card is needed.
- **Fast by default:** Spreads the work evenly over every CPU core, so one huge area no longer holds up the whole compile. A large map that ran for hours without finishing now takes minutes. The old `-cuda` flag is still accepted; it prints a notice and does nothing.
- **Same result, every time:** The visibility it writes is the same on every run and with any number of cores. (On several cores, the original tool's own result can change slightly from run to run.) It follows the original tool's method with more precise arithmetic, so on large maps it keeps a few far-away spots the original could wrongly hide.
- **Optional quick mode for huge open maps (`-mergeflow`):** Off unless you ask for it. It finished in about a minute on a map the normal mode cannot finish at all, and in seconds on ordinary maps. Its result is close to the normal mode's but not identical: on the maps tested so far it marks up to about one percent more as visible and, rarely, leaves out a handful of spots the normal mode includes. Nothing has been seen missing in game, but check your map before you ship with it.
- **Hand-placed vis clusters are optional:** `func_viscluster` brushes were there to make the compile finish on open maps. With the quick mode you can leave them out. The map file gets a few megabytes larger without them; compiling an open outdoor map with `vbsp_lmo -blocksize 0` takes most of that back.

### 4. VRAD RTX (`vrad_rtx.exe`)
Hardware-accelerated global illumination and radiosity bounce lighting.
- **OptiX Raytracing:** Hardware-accelerated VisMatrix generation, radiosity bouncing, and shadow ray batching.
- **Meta-Batching Architecture:** A highly parallelized data strategy that significantly outperforms legacy Source CPU lighting algorithms.
- **Close to the original, corrected where the original is wrong:** The lighting matches the original VRAD to within a fraction of a percent, except in four places where the original works out the light wrongly and this one does not: the light bounced around corners and beside small objects, the light bounced out of the edge of a shadow, the shadows of see-through prop textures, and sunlight leaking through the seams of the sky. The corrections are small and show up as slightly more accurate bounce light and shadow edges. Run after run the lighting is the same, and on the graphics card it is the same as on the CPU to within a few hundredths of a percent.

## Key Improvements Across All Tools

- **Portable Filesystem Handling:** Legacy SDK tools often demanded execution from within a specific `bin` folder. All tools here utilize modernized `|all_source_engine_paths|` resolution logic, allowing you to run them from anywhere.
- **Advanced Game Resolution:** Can cleanly run against remote content through the new `-binroot` flag (ideal for Garry's Mod compatibility, taking advantage of the SDK 2013 Multiplayer base).
- **Modernized Limits & Cleanup:** Raised thread limits from the ancient 16 up to 64 maximum threads, stripped out obsolete VMPI (Valve Message Passing Interface) dependencies to prevent crashes, and fixed various threading pool deadlocks (such as pipe hangs in PowerShell environments).
- **Validation Suite:** An ironclad set of PowerShell and Python scripts (`run_compare_tests.ps1` in `game/bin/x64/tests/compare`, for both vrad and vvis) to ensure pixel and bit-perfect fidelity against all modifications.

## Build Requirements

If compiling the tools from source:
- Visual Studio 2026 (untested on older versions)
- NVIDIA CUDA Toolkit 13.4 (13.2 or newer works; 13.1 does not)
- NVIDIA OptiX SDK 9.1.0 
- Python 3.10+ (for using `lmoptimizer`, tools, and validation scripts)

To build: run `src\createallprojects.bat`, open `src\mapping_tools.sln` in Visual Studio, and build the Release configuration. The tools land in `game\bin\x64`.

## Usage

Tested primarily heavily on an RTX 3090, but should work on comparable hardware.

1. Replace your existing `vvis.exe`, `vrad.exe`, and `vbsp.exe` with the compiled binaries, the `.dll` files VVIS and VRAD load, and the `.ptx` files VRAD and bspwalk use inside your workflow.
2. The core compilers run as drop-in replacements for standard builds.
3. For Python tools, you can open `game/bin/x64/gui/lmoptimizer_gui.bat` (or run `gui/lmoptimizer_gui.py`) to start the GUI. The command-line tools are in `game/bin/x64/scripts`.

In compile scripts:
```bat
vvis_optix.exe -game <path_to_mod_folder> <mapname>
vrad_rtx.exe -rtx -game <path_to_mod_folder> <mapname>
```

`-rtx` runs VRAD on the graphics card; without it VRAD works the original way. VVIS needs no flag.

**Garry's Mod Note:** Because GMod binaries are unique, please specify `-binroot <Path_To_Source_SDK_2013_Multiplayer>` when utilizing these tools against GMod maps so that it successfully locates and mounts the correct required core HL2 library resources.

## License

Derived from the Source SDK 2013 Base. See [LICENSE](LICENSE) for details.
