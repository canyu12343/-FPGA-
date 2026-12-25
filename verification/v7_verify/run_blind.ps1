param([int[]]$Seeds=@(20261227,20261229),[int]$Count=100)
$ErrorActionPreference="Stop"
Set-Location "$PSScriptRoot/../.."
$tag=Get-Date -Format yyyyMMdd_HHmmss_fff
$root="$PWD/.sim_out/v7/frozen_$tag"
$out="$PWD/board_test_kit/results_v7/blind_$tag"
New-Item -Type Directory $root,$out | Out-Null
foreach($dir in 'verification/sim_python','software/host_pc'){
    New-Item -Type Directory "$root/$dir" | Out-Null
    Copy-Item "$dir/*.py" "$root/$dir"
}
Get-ChildItem $root -Recurse -File | Get-FileHash | Export-Csv "$out/snapshot.csv"
foreach($seed in $Seeds){
    & python -X utf8 -s -B -u "$root/verification/sim_python/contest_v7.py" --out-dir "$out" --unseen-seed $seed --unseen-count $Count *> "$out/$seed.log"
    $rc=$LASTEXITCODE
    if(!(Test-Path "$out/unseen_frozen_v7_seed$($seed)_summary.json")){throw "Incomplete run $seed"}
    "$seed exit=$rc" | Tee-Object "$out/status.log" -Append
}
