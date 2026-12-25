param([int[]]$Seeds=@(20270211,20270213),[int]$Count=100)
$ErrorActionPreference="Stop"
Set-Location "$PSScriptRoot/../.."
$tag=Get-Date -Format yyyyMMdd_HHmmss_fff
$root="$PWD/.sim_out/v8/frozen_$tag"
$out="$PWD/board_test_kit/results_v8/blind_$tag"
New-Item -Type Directory $root,$out | Out-Null
foreach($dir in 'verification/sim_python','software/host_pc'){
    New-Item -Type Directory "$root/$dir" | Out-Null
    Copy-Item "$dir/*.py" "$root/$dir"
}
Get-ChildItem $root -Recurse -File | Get-FileHash | Export-Csv "$out/snapshot.csv"
$failed=0
foreach($seed in $Seeds){
    & python -X utf8 -s -B -u "$root/verification/sim_python/contest_v8.py" --out-dir "$out" --unseen-seed $seed --unseen-count $Count *> "$out/$seed.log"
    $rc=$LASTEXITCODE
    if(!(Test-Path "$out/unseen_frozen_v8_seed$($seed)_summary.json")){throw "Incomplete run $seed"}
    if($rc){$failed++}
    "$seed exit=$rc" | Tee-Object "$out/status.log" -Append
}

exit $failed
