# VVIS-OPTIX Test Manifest
# Each entry defines a test case for the three-way validation harness.
#
# Three-Way Test Strategy:
#   ref-cpu  = vvis.exe        (SDK reference binary) — the reference to stay close to
#   cpu      = vvis_optix.exe   -threads ControlThreads — compared to ref-cpu
#   gpu      = vvis_optix.exe   (all threads) — must match cpu bit for bit
# Since #89 vvis_optix keeps its portal geometry in double, so it is not expected to equal the SDK's
# float vvis: it keeps cluster pairs float rounding dropped. Both legs run the default, merged-window flow,
# which also keeps some pairs stock's chain-by-chain flow rules out (docs/vvis_mergeflow.md). A small ref-cpu
# difference is by design.
#
# Keys:
#   MapName             - VMF filename (without extension) in tests\compare\maps\
#   ModDir              - Relative path to the game mod directory
#   VbspSource          - "local" (vbsp.exe in game\bin\x64) or "sdk" (SDK Base 2013 vbsp.exe)
#   ExtraVbspArgs       - Additional vbsp arguments (array of strings)
#   TimeoutMultiplier   - GPU timeout = max(MinTimeoutSeconds, CpuTime * Multiplier)
#   MinTimeoutSeconds   - Floor for the timeout calculation (seconds)
#   RefCpuTolerance     - Max visual diff % for ref-cpu vs cpu
#   CpuGpuTolerance     - Max diff % for cpu vs gpu (0: the PVS does not depend on the thread count)
#   ControlThreads      - -threads for the cpu leg (1 = one thread; any count writes the same PVS; more on maps
#                         too slow for one thread)
#   ArchiveSuffix       - Subfolder suffix in tests\out\logs\
#   Groups              - Array of group tags for -Group selection
#
# Test names say which map they run: fightspace3 = fightspace3_unittest.vmf,
# trainstation_02 = d1_trainstation_02_hrcs.vmf. Both are in the "production" group.

@{
    basic           = @{
        MapName           = "validation"
        ModDir            = "E:\Steam\steamapps\common\Source SDK Base 2013 Multiplayer\sourcetest"
        VbspSource        = "sdk"
        ExtraVbspArgs     = @()
        TimeoutMultiplier = 1.5
        MinTimeoutSeconds = 30
        RefCpuTolerance   = 0.5
        CpuGpuTolerance   = 0.0
        ControlThreads    = 1
        ArchiveSuffix     = "basic"
        Groups            = @("core")
    }
    harder          = @{
        MapName           = "validation_harder"
        ModDir            = "E:\Steam\steamapps\common\Source SDK Base 2013 Multiplayer\sourcetest"
        VbspSource        = "sdk"
        ExtraVbspArgs     = @()
        TimeoutMultiplier = 1.5
        MinTimeoutSeconds = 30
        RefCpuTolerance   = 0.5
        CpuGpuTolerance   = 0.0
        ControlThreads    = 1
        ArchiveSuffix     = "harder"
        Groups            = @("core")
    }
    visibility      = @{
        MapName           = "validation_vvis_visibility"
        ModDir            = "E:\Steam\steamapps\common\Source SDK Base 2013 Multiplayer\sourcetest"
        VbspSource        = "sdk"
        ExtraVbspArgs     = @()
        TimeoutMultiplier = 5.0
        MinTimeoutSeconds = 60
        RefCpuTolerance   = 0.5
        CpuGpuTolerance   = 0.0
        ControlThreads    = 1
        ArchiveSuffix     = "visibility"
        Groups            = @("core")
    }
    fightspace3     = @{
        MapName           = "fightspace3_unittest"
        ModDir            = "E:\Steam\steamapps\common\Source SDK Base 2013 Multiplayer\sourcetest"
        VbspSource        = "sdk"
        ExtraVbspArgs     = @("-notjunc")
        TimeoutMultiplier = 5.0
        MinTimeoutSeconds = 60
        RefCpuTolerance   = 0.5
        CpuGpuTolerance   = 0.0
        ControlThreads    = 4
        ArchiveSuffix     = "fightspace3"
        Groups            = @("production")
    }
    trainstation_02 = @{
        MapName           = "d1_trainstation_02_hrcs"
        ModDir            = "E:\Steam\steamapps\common\Source SDK Base 2013 Multiplayer\sourcetest"
        VbspSource        = "sdk"
        ExtraVbspArgs     = @("-notjunc")
        TimeoutMultiplier = 5.0
        MinTimeoutSeconds = 60
        RefCpuTolerance   = 0.5
        CpuGpuTolerance   = 0.0
        ControlThreads    = 4
        ArchiveSuffix     = "trainstation_02"
        Groups            = @("production")
    }
}
