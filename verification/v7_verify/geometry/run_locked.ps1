# A single attempt per seed, after external data and source hashes have been frozen.
$ErrorActionPreference='Stop'
Set-Location "$PSScriptRoot/../../.."
$d="$PWD/board_test_kit/results_v7/external_geo_01"
$bench="$d/frozen/verification/sim_python/contest_v7.py"
if(!(Test-Path "$d/held.ok")){throw "Finish external scoring before launching synthesis-free regressions"}
New-Item -ItemType Directory "$d/synthetic" | Out-Null
(Get-Process -Id $PID).PriorityClass="BelowNormal"
function Confirm-GeoFreeze {
    python -X utf8 -s -B "$PSScriptRoot/freeze.py" verify
    if($LASTEXITCODE){throw "Snapshot mismatch"}
}
foreach($seed in 20261227,20261229){
    while ((Get-CimInstance Win32_OperatingSystem).FreePhysicalMemory -lt 3500000 -and
           (Get-Process -Id 40392,31128,44768 -ErrorAction SilentlyContinue | Where-Object {$_.Name -eq 'pwsh'})){
        Start-Sleep -Seconds 60
    }
    Confirm-GeoFreeze
    "$(Get-Date -Format o) START $seed" | Tee-Object "$d/synthetic/status.log" -Append
    python -s -B -u -X utf8 $bench --unseen-seed $seed --unseen-count 100 --out-dir "$d/synthetic" *> "$d/synthetic/$seed.log"
    $rc=$LASTEXITCODE
    $f="$d/synthetic/unseen_frozen_v7_seed$seed"
    if(!(Test-Path "$($f)_summary.json") -or @(Import-Csv "$($f)_scenes.csv").Count -ne 400){
        throw "Interrupted or missing results for $seed. No automatic retry."
    }
    Confirm-GeoFreeze
    "$(Get-Date -Format o) DONE $seed rc=$rc" | Tee-Object "$d/synthetic/status.log" -Append
    python -s -B -X utf8 "$PSScriptRoot/report.py"
}

