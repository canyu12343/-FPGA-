$ErrorActionPreference="Stop"
Set-Location "$PSScriptRoot/../.."
$env:PATH="D:/cerc01/oss-cad-suite/bin;D:/cerc01/oss-cad-suite/lib;"+$env:PATH
$run="$PWD/.sim_out/v9/cache_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -ItemType Directory $run | Out-Null
$src=@("hardware/fpga_core/sgm_feedback_v6.v","hardware/fpga_core/sgm_min_cache_v9.v","verification/v9_verify/tb_cache.sv")
Get-FileHash $src | Export-Csv "$run/src.csv"
iverilog -g2012 -s tb_cache -o "$run/check.vvp" @src
if($LASTEXITCODE){throw "compile error"}
vvp "$run/check.vvp" | Tee-Object "$run/sim.log"
if($LASTEXITCODE -or !(Select-String -Quiet "^PASS" "$run/sim.log")){throw "disparity mismatch"}
"PASS $run"
