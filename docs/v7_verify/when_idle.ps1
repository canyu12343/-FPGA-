param([int]$FreeMiB=2300)
$ErrorActionPreference='Stop'
Set-Location "$PSScriptRoot/../.."
do {
    $mem=Get-CimInstance Win32_OperatingSystem
    if($mem.FreeVirtualMemory -gt 1024*$FreeMiB -and $mem.FreePhysicalMemory -gt 1024*1200){break}
    Start-Sleep -Seconds 30
} while($true)
& pwsh -NoProfile -File "$PSScriptRoot/run_io.ps1"
exit $LASTEXITCODE
