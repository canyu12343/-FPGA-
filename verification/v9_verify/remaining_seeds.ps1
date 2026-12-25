# Use one snapshot for seed 1 and 3. Only run after the seed 2 experiment.
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$first="20261220_023451_519"
$frames="A3_20261220_023452_059"
$evidence=Join-Path $root "verification/board_test_kit/results_v9/timing/${first}_s2.json"
$r=Get-Content $evidence -Raw | ConvertFrom-Json
if(!$r.passed -or $r.fmax_mhz -lt 100){throw "Initial routed timing has not passed"}
$rtl=Join-Path $root ".sim_out/pds_v9/$first/src/fpga_core"
foreach($n in 'sgm_min_cache_v9.v','sgm_5path_wta_fused.v'){
    if((Get-FileHash -LiteralPath "$rtl/$n").Hash -ne (Get-FileHash -LiteralPath "$root/hardware/fpga_core/$n").Hash){throw "RTL changed: $n"}
}
$source=Get-Content -Raw "$root/hardware/fpga_core/sgm_feedback_v6.v"
$aux=Get-Content -Raw "$root/hardware/fpga_core/sgm_min_cache_v9.v"
$expected=$source.Replace("parameter MIN_CACHE = 0","parameter MIN_CACHE = 1")+[Environment]::NewLine+$aux
if($expected.TrimEnd() -cne (Get-Content -Raw "$rtl/sgm_feedback_v6.v").TrimEnd()){throw "Snapshot mismatch"}
python -B -s "$PSScriptRoot/compare_frames.py" $frames $first
if($LASTEXITCODE){throw "Frame CRC or source verification failed"}
& "$PSScriptRoot/run_pds.ps1" -Seeds @(1,3) -Cache 1
exit $LASTEXITCODE

