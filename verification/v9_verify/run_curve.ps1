$ErrorActionPreference='Stop'
Set-Location "$PSScriptRoot/../.."
$d="$PWD/verification/board_test_kit/results_v9/curve_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -ItemType Directory $d | Out-Null
$env:PATH="D:/cerc01/oss-cad-suite/bin;D:/cerc01/oss-cad-suite/lib;"+$env:PATH
$inputs=@("hardware/fpga_core/sgm_local_curve_v9.v","verification/v9_verify/tb_local_curve_v9.sv")
Get-FileHash -Path $inputs|Export-Csv "$d/sources.csv"
Write-Output $d
iverilog -g2012 -s tb_local_curve_v9 -o "$d/short.vvp" @inputs
if($LASTEXITCODE){throw "compile failed"}
vvp "$d/short.vvp" | Tee-Object "$d/test.log"
if($LASTEXITCODE -or !(Select-String -Path "$d/test.log" -Quiet 'PASS all 6 local-curve')){throw "unit test failed"}
