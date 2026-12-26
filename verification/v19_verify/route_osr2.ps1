# Run only the compiler. The checked project has no programmer/load command.
param([Parameter(Mandatory)][ValidatePattern('^osr2_\d{8}_\d{6}_\d{6}_s[123]$')][string]$Run)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath "$PSScriptRoot/../..").Path
$d = (Resolve-Path -LiteralPath "$root/.sim_out/v19/$Run").Path
$bin = if ($env:PG200_PDS) { $env:PG200_PDS } else { 'D:/PDS_2025.2/PDS_2025.2-ads/bin' }
$exe = (Resolve-Path -LiteralPath "$bin/pds_shell.exe").Path
python -s -B -X utf8 "$PSScriptRoot/test_osr2.py" --verify $Run
if ($LASTEXITCODE -ne 0) { throw 'Staging or Icarus evidence changed' }
foreach ($name in 'build.log','status.log','prj_tasks','contest_board_v9.pds') {
    if (Test-Path -LiteralPath "$d/$name") { throw 'Use a new staging directory' }
}
if (Get-Process -Name pds_shell -ErrorAction SilentlyContinue) { throw 'A compiler is active' }
if (([IO.DriveInfo]::new([IO.Path]::GetPathRoot($d))).AvailableFreeSpace -lt 10GB) { throw 'Check free space' }
# Last complete parent required a 5 GB pool at STA. FreeVirtualMemory is in KiB.
if ((Get-CimInstance Win32_OperatingSystem).FreeVirtualMemory -lt 6400000) { throw 'Insufficient commit headroom' }
if (Test-Path -LiteralPath "$d/panel_implementation") {
    python -s -B -X utf8 "$PSScriptRoot/board19_osr2_profile.py" $Run
} else {
    python -s -B -X utf8 "$PSScriptRoot/board19_osr2_profile.py" $Run --prepare
}
if ($LASTEXITCODE -ne 0) { throw 'V17 panel implementation binding failed' }
python -s -B -X utf8 "$PSScriptRoot/board19_osr2_io.py" $Run
if ($LASTEXITCODE -ne 0) { throw 'OSR2 board IO regression did not pass' }
python -s -B -X utf8 "$PSScriptRoot/board19_osr2_packets.py" $Run
if ($LASTEXITCODE -ne 0) { throw 'OSR2 whole-frame regression did not pass' }
$previous = $env:GBE_V9_SEED
$env:GBE_V9_SEED = $Run.Substring($Run.Length-1)
Push-Location -LiteralPath $d
try {
    "$(Get-Date -Format o) START $Run" | Tee-Object -FilePath status.log
    $process = Start-Process -FilePath $exe -WorkingDirectory $d -ArgumentList '-file',('"'+$d.Replace('\','/')+'/panel_implementation/run.tcl"') -WindowStyle Hidden -PassThru -RedirectStandardOutput "$d/build.log" -RedirectStandardError "$d/compiler.err"
    $process.PriorityClass = 'BelowNormal'
    $process.WaitForExit()
    if ($process.ExitCode -ne 0 -or !(Select-String -Quiet -Pattern '^GBE_V9_COMPLETE' -LiteralPath build.log)) {
        "$(Get-Date -Format o) FAILED $Run" | Tee-Object -FilePath status.log -Append
        throw 'Compiler did not finish'
    }
    python -s -B -X utf8 "$PSScriptRoot/board19_osr2_profile.py" $Run
    if ($LASTEXITCODE -ne 0) { throw 'Changed source during build' }
    "$(Get-Date -Format o) DONE $Run" | Tee-Object -FilePath status.log -Append
} finally {
    Pop-Location
    $env:GBE_V9_SEED = $previous
}
