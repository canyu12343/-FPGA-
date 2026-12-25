# Foreground function test in a private snapshot. No clocks or programmer connected.
param([Parameter(Mandatory)][ValidatePattern('^live_sim_\d{8}_\d{6}_\d{3}$')][string]$Snapshot,
      [int]$WaitPid=0)
$ErrorActionPreference='Stop'
Set-Location "$PSScriptRoot/../.."
$here=(Resolve-Path -LiteralPath ".sim_out/v9/$Snapshot").Path
if($WaitPid -and (Get-Process -Id $WaitPid -ErrorAction SilentlyContinue)){
    Write-Output "$(Get-Date -Format o) Awaiting implementation and power completion ($WaitPid)"
    Wait-Process -Id $WaitPid -ErrorAction SilentlyContinue
}
if(Get-Process -Name 'pds_shell' -ErrorAction SilentlyContinue){throw 'Another running PDS job, no concurrent launch'}
if(Test-Path -LiteralPath "$here/identity/obj"){throw 'Select a fresh stage'}
$me=[System.Diagnostics.Process]::GetCurrentProcess()
if([Environment]::ProcessorCount -eq 16){$me.ProcessorAffinity=[IntPtr]0x500}
"$(Get-Date -Format o) $Snapshot started" | Tee-Object "$here/status.log"
python -s -B -u -X utf8 verification/v9_verify/local_live.py --run $Snapshot
if($LASTEXITCODE){throw 'Functional verification failed; inspect per-case logs'}
python -s -B -u -X utf8 verification/v9_verify/local_live.py --check $Snapshot
if($LASTEXITCODE){throw 'Independent receipt check failed'}
"$(Get-Date -Format o) verified" | Tee-Object "$here/status.log" -Append
