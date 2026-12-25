# One-time local paired measurements. Never changes a driver or opens a window.
[CmdletBinding()]
param(
    [Parameter(Mandatory)][ValidateRange(1,1000000)][int]$Interface,
    [ValidateRange(30,900)][int]$Seconds=120,
    [ValidateRange(1024,65535)][int]$Port=18615,
    [switch]$Reverse
)
Set-StrictMode -Version Latest
$ErrorActionPreference="Stop"
$root=(Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$python=(Get-Command python -CommandType Application | Select-Object -First 1).Source
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
$env:MKL_NUM_THREADS='1'
$base=Join-Path $root 'board_test_kit/results_v11'
$dest=Join-Path $base ("queue_"+(Get-Date -Format 'yyyyMMdd_HHmmss_ffffff'))
[void](New-Item -ItemType Directory -Path $dest)
Write-Output (Split-Path $dest -Leaf)
function Get-QueueCounters {
    $adapter=Get-NetAdapter -InterfaceIndex $Interface
    if ($adapter.Status -ne 'Up' -or -not $adapter.HardwareInterface -or $adapter.ReceiveLinkSpeed -lt 1000000000) {
        throw 'Expected connected physical gigabit link'
    }
    $s=$adapter | Get-NetAdapterStatistics
    return [ordered]@{
        discard=[long]$s.ReceivedDiscardedPackets
        errors=[long]$s.ReceivedPacketErrors
        unicast=[long]$s.ReceivedUnicastPackets
        bytes=[long]$s.ReceivedBytes
    }
}
function Get-QueueMemory {
    $sys=Get-CimInstance -ClassName Win32_OperatingSystem
    return [int[]](@([int]($sys.FreePhysicalMemory/1024),[int]($sys.FreeVirtualMemory/1024)))
}
function Write-QueueRecord([string]$PathName,$Record){
    $out=$Record | ConvertTo-Json -Depth 6 -Compress
    [IO.File]::WriteAllText($PathName,$out+[char]10,[Text.UTF8Encoding]::new($false))
}
$methods=@('direct','wide','iocp','iocp','wide','direct')
if ($Reverse) { $methods=@('iocp','direct','wide','wide','direct','iocp') }
Write-QueueRecord (Join-Path $dest 'plan.json') ([ordered]@{order=$methods;seconds=$Seconds;port=$Port;interface=$Interface;
    script=(Get-FileHash -LiteralPath $PSCommandPath -Algorithm SHA256).Hash})
$n=0
foreach ($method in $methods){
    $n++
    $deadline=(Get-Date).AddMinutes(30)
    $ok=0
    do {
        $mem=Get-QueueMemory
        if ($mem[0] -ge 3600 -and $mem[1] -ge 5400) { $ok++ } else { $ok=0 }
        if ($ok -ge 2) { break }
        if ((Get-Date) -gt $deadline) { throw 'Other workloads active for 30 min' }
        Start-Sleep -Seconds 5
    } while ($true)
    $log=Join-Path $dest ("run"+$n+".log")
    $err=Join-Path $dest ("error"+$n+".log")
    $minRAM=$mem[0]
    $minCommit=$mem[1]
    $before=Get-QueueCounters
    $watch=[Diagnostics.Stopwatch]::StartNew()
    $p=Start-Process -FilePath $python -WorkingDirectory $root -WindowStyle Hidden -PassThru -RedirectStandardOutput $log -RedirectStandardError $err -ArgumentList @('-s','-B','-X','utf8','verification/v11_verify/contest_studio.py','--port',$Port,'--seconds',$Seconds,'--live-only','--reader',$method)
    while (-not $p.WaitForExit(5500)) {
        $mem=Get-QueueMemory
        $minRAM=[Math]::Min($minRAM,$mem[0])
        $minCommit=[Math]::Min($minCommit,$mem[1])
    }
    $p.WaitForExit()
    $after=Get-QueueCounters
    $wall=$watch.Elapsed.TotalSeconds
    if ($p.ExitCode -ne 0) { throw ("Receiver failed in "+$method+", inspect local log "+$n) }
    $line=Get-Content -LiteralPath $log -TotalCount 1
    if ($line -notmatch '^contest_[0-9]{8}_[0-9]{6}_[0-9]{6}$') { throw 'No fresh trial' }
    $path=Join-Path (Join-Path $base $line) 'summary.json'
    $summary=Get-Content -LiteralPath $path -Raw | ConvertFrom-Json
    if ($summary.failure -or $summary.stored_images -or $summary.receiver.readers.native.mode -ne $method) {
        throw 'Unexpected receiver state'
    }
    $delta=[ordered]@{}
    foreach($name in $before.Keys){
        $delta[$name]=$after[$name]-$before[$name]
        if ($delta[$name] -lt 0) { throw 'Adapter reset' }
    }
    # Adapter deltas cover process start/exit too. They must not be attributed
    # to individual frame sequence numbers or added to the wire counters.
    $record=[ordered]@{order=$n;reader=$method;session=$line;nic=$delta;wall=$wall;min_ram=$minRAM;
        min_commit=$minCommit;start=(Get-FileHash -LiteralPath (Join-Path $base "$line/start.json")).Hash;
        sha=(Get-FileHash -LiteralPath $path).Hash}
    Write-QueueRecord (Join-Path $dest ("row"+$n+".json")) $record
    Write-Output ("{0} {1} complete {2}/{3}, interface discards {4}, minimum RAM {5}" -f $n,$method,$summary.complete,$summary.expected,$delta.discard,$minRAM)
    if ($summary.complete -le 0) { throw 'No current board observations' }
}
