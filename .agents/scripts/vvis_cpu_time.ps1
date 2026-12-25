# vvis_cpu_time.ps1 -- CPU seconds and wall seconds of vvis builds, interleaved, on copies of the same BSP+PRT pairs.
#
#   pwsh .agents/scripts/vvis_cpu_time.ps1 -Maps <dir with <map>/<map>.bsp and .prt> -Game <game dir> `
#        -Builds none=<bin dir>,A=<bin dir>,B=<bin dir> -Names d1_trainstation_03 [-Flow default|exact|merge] `
#        [-Rounds 2] `
#        [-Extra '-threads','1'] [-WorkDir <dir>]
#
# Every build runs `vvis_optix.exe -game <game> [flow option] [-occluders] [Extra] <bsp>` (the label "none" runs
# without -occluders, the baseline of the flag's cost); the builds take turns, A B A B..., on each map. Prints one
# line per run: map, label, round, process CPU seconds (all threads, user + kernel), wall seconds, BSP size.
#
# -Flow: exact passes -nomergeflow, merge passes -mergeflow, default passes neither. The merged-window flow is the
# default since 2026-12-25; a build from before that does not know -nomergeflow, and its default is the exact flow.
#
# Why CPU seconds: the dev box is shared and often full, and the wall clock of a 32-thread run then measures
# the neighbours. With `-Extra '-threads','1'` the CPU seconds of one thread are the cost of the work whatever
# the load (a spinning pool thread of a many-thread run counts as CPU too). `cycle` counters built into a tool
# (OCC_PROFILE's rdtsc) count the cycles a thread spent descheduled as well and read 2-3x on a busy box.
param(
    [Parameter(Mandatory)][string]$Maps,
    [Parameter(Mandatory)][string]$Game,
    [Parameter(Mandatory)][string[]]$Builds,
    [Parameter(Mandatory)][string[]]$Names,
    [ValidateSet('default', 'exact', 'merge')][string]$Flow = 'default',
    [int]$Rounds = 2,
    [string[]]$Extra = @(),
    [string]$WorkDir = (Join-Path ([IO.Path]::GetTempPath()) 'vvis_cpu_time')
)
New-Item -ItemType Directory -Force $WorkDir | Out-Null
foreach ($m in $Names) {
    for ($r = 1; $r -le $Rounds; $r++) {
        foreach ($b in $Builds) {
            $label, $bin = $b.Split('=', 2)
            $d = Join-Path $WorkDir $label
            New-Item -ItemType Directory -Force $d | Out-Null
            Copy-Item (Join-Path $Maps "$m\$m.bsp"), (Join-Path $Maps "$m\$m.prt") $d -Force
            $argList = @('-game', ('"' + $Game + '"'))
            if ($Flow -eq 'exact') { $argList += '-nomergeflow' }
            if ($Flow -eq 'merge') { $argList += '-mergeflow' }
            if ($label -ne 'none') { $argList += '-occluders' }
            $argList += $Extra
            $argList += ('"' + (Join-Path $d "$m.bsp") + '"')
            $sw = [Diagnostics.Stopwatch]::StartNew()
            $p = Start-Process -FilePath (Join-Path $bin 'vvis_optix.exe') -ArgumentList $argList -WorkingDirectory $bin `
                -PassThru -WindowStyle Hidden -RedirectStandardOutput (Join-Path $d 'out.txt') -RedirectStandardError (Join-Path $d 'err.txt')
            $p.WaitForExit()
            $sw.Stop()
            '{0,-26} {1,-8} r{2} cpu {3,8:N1}s wall {4,7:N1}s bsp {5}' -f $m, $label, $r, $p.TotalProcessorTime.TotalSeconds,
                $sw.Elapsed.TotalSeconds, (Get-Item (Join-Path $d "$m.bsp")).Length
        }
    }
}
