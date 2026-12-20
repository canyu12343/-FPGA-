# Read-only observation of the original process handles, no relaunch or hardware access.
param([int[]]$Jobs=@(32284,27468,40396))
$ErrorActionPreference="Stop"
Set-Location "$PSScriptRoot/../.."
$handles=@(Get-Process -Id $Jobs -ErrorAction SilentlyContinue)
do {
    $active=@($handles | Where-Object { !$_.HasExited })
    & python -X utf8 -B -s "$PSScriptRoot/evidence.py"
    if($LASTEXITCODE){Write-Warning "Evidence reader returned $LASTEXITCODE"}
    if($active.Count){Start-Sleep -Seconds 120}
} while($active.Count)
