# Guard42 PDS compiler only. Do not program a board or reuse a build directory.
param(
    [Parameter(Mandatory)][ValidatePattern('^osr2_guard42_\d{8}_\d{6}_\d{6}_s[123]$')][string]$Run,
    [switch]$CheckOnly
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath "$PSScriptRoot/../..").Path
$d = (Resolve-Path -LiteralPath "$root/.sim_out/v19/$Run").Path
$bin = if ($env:PG200_PDS) { $env:PG200_PDS } else { 'D:/PDS_2025.2/PDS_2025.2-ads/bin' }
$exe = (Resolve-Path -LiteralPath "$bin/pds_shell.exe").Path
function Assert-Guard42CompilerSlot {
    foreach ($name in 'build.log','status.log','prj_tasks','compiler.err','contest_board_v9.pds') {
        if (Test-Path -LiteralPath "$d/$name") { throw 'New Guard42 staging directory required' }
    }
    if (Get-Process -Name pds_shell -ErrorAction SilentlyContinue) { throw 'A compiler is active' }
    if (([IO.DriveInfo]::new([IO.Path]::GetPathRoot($d))).AvailableFreeSpace -lt 10GB) { throw 'Check free space' }
    $os = Get-CimInstance Win32_OperatingSystem
    if ($os.FreeVirtualMemory -lt 6400000) { throw 'Insufficient commit headroom' }
    if ($os.FreePhysicalMemory -lt 2097152) { throw 'Under 2 GiB available physical memory' }
}
if (-not $CheckOnly) { Assert-Guard42CompilerSlot }
python -s -B -X utf8 "$PSScriptRoot/board19_osr2_guard_gate.py" $Run --preflight
if ($LASTEXITCODE -ne 0) { throw 'Guard42 source, startup or whole-frame evidence failed' }
if ($CheckOnly) { Write-Output 'PASS preflight only. No PDS invocation.'; return }
Assert-Guard42CompilerSlot
$previous = $env:GBE_V9_SEED
$env:GBE_V9_SEED = $Run.Substring($Run.Length-1)
Push-Location -LiteralPath $d
try {
    "$(Get-Date -Format o) START $Run" | Tee-Object -FilePath status.log
    $process = Start-Process -FilePath $exe -WorkingDirectory $d -ArgumentList '-file',('"'+$d.Replace('\','/')+'/panel_implementation/run.tcl"') -WindowStyle Hidden -PassThru -RedirectStandardOutput "$d/build.log" -RedirectStandardError "$d/compiler.err"
    # Use the normal process class. Lower classes were starved for minutes
    # during co-resident CPU work on this machine.
    $process.PriorityClass = 'Normal'
    $process.WaitForExit()
    if ($process.ExitCode -ne 0 -or !(Select-String -Quiet -Pattern '^GBE_V9_COMPLETE' -LiteralPath build.log)) {
        "$(Get-Date -Format o) FAILED $Run" | Tee-Object -FilePath status.log -Append
        throw 'Compiler did not finish'
    }
    python -s -B -X utf8 "$PSScriptRoot/board19_osr2_guard_gate.py" $Run --preflight
    if ($LASTEXITCODE -ne 0) { throw 'Changed Guard42 evidence during compilation' }
    "$(Get-Date -Format o) DONE $Run" | Tee-Object -FilePath status.log -Append
} finally {
    Pop-Location
    $env:GBE_V9_SEED = $previous
}
