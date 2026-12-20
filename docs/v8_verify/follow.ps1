# Observe only the active V8 jobs, and stop on the last exit.
$ErrorActionPreference = 'Stop'
Set-Location "$PSScriptRoot/../.."
$jobs = @(Get-Process -Id 44768,40392,31128,41400 -ErrorAction SilentlyContinue |
    Where-Object { $_.ProcessName -eq 'pwsh' -and $_.StartTime -lt [datetime]'2026-12-19 22:00:00' })
do {
    $alive = @($jobs | Where-Object { !$_.HasExited })
    python -s -X utf8 -B "$PSScriptRoot/report.py"
    "$(Get-Date -Format o) reporter=$LASTEXITCODE active=$($alive.Id -join ',')"
    if ($alive.Count) {Start-Sleep -Seconds 90}
} while ($alive.Count)

