# Offline GBE board timing. No programming, device access or bitstream generation.
param(
 [Parameter(Mandatory)][ValidatePattern('^board_io_\d{8}_\d{6}_\d{3}$')][string]$Proof,
 [ValidateSet(1,2,3)][int[]]$Seeds=@(1,2,3),[int]$WaitPid=0,[switch]$StageOnly)
$ErrorActionPreference='Stop'
$me=Get-Process -Id $PID
$me.PriorityClass='BelowNormal'
$me.ProcessorAffinity=0x1d00
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$stamp=Get-Date -Format yyyyMMdd_HHmmss_fff
$jobs=@()
foreach($s in $Seeds){
    $name="board_${stamp}_s$s"
    python -s -B -X utf8 "$PSScriptRoot/board_stage.py" $name $Proof
    if($LASTEXITCODE){throw 'Board preflight failed'}
    $jobs+=$name
}
if($StageOnly){exit 0}
if($WaitPid -and (Get-Process -Id $WaitPid -ErrorAction SilentlyContinue)){
    Write-Output "$(Get-Date -Format o) QUEUED until PID $WaitPid"
    Wait-Process -Id $WaitPid -ErrorAction SilentlyContinue
}
$failed=0
foreach($j in $jobs){
    $base="$root/.sim_out/pds_v10/$j"
    while((Get-CimInstance Win32_OperatingSystem).FreeVirtualMemory -lt 4MB){Start-Sleep -Seconds 60}
    if((Get-PSDrive D).Free -lt 10GB){throw 'Disk too full for board PDS'}
    if(Get-Process -Name pds_shell -ErrorAction SilentlyContinue){throw 'PDS busy'}
    python -s -B -X utf8 "$PSScriptRoot/board_stage.py" $j
    if($LASTEXITCODE){throw 'Snapshot mismatch'}
    $env:GBE_V9_SEED=$j.Substring($j.Length-1)
    Set-Location $base
    "$(Get-Date -Format o) START $j" | Tee-Object status.log
    & 'D:/PDS_2025.2/PDS_2025.2-ads/bin/pds_shell.exe' -file "$base/src/build.tcl" *> build.log
    $rc=$LASTEXITCODE
    $report="$base/prj_tasks/pnr_1/report_timing/contest_board_v9.rtr"
    if($rc -ne 0 -or !(Test-Path $report) -or !(Select-String -Quiet 'V10_BOARD_TIMING_COMPLETE' build.log)){
        $failed++
        "$(Get-Date -Format o) FAILED $j rc=$rc" | Tee-Object status.log -Append
        continue
    }
    $result=(Select-String 'Design Summary' $report|Select-Object -First 1).Line
    if($result -notmatch 'All Constraints Met' -or (Select-String -Quiet 'Adm-4096|DRC-20(18|64)|^E:' build.log)){$failed++}
    "$(Get-Date -Format o) DONE $j $result" | Tee-Object status.log -Append
}
exit $failed
