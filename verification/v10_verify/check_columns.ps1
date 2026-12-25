# Full reference vs local history, independent of other PDS inputs.
$ErrorActionPreference='Stop'
. "$PSScriptRoot/stage_v10.ps1"
$base=(Resolve-Path "$PSScriptRoot/../..").Path
$dir="$base/.sim_out/v10/columns_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
$src="$dir/src"
New-Item -ItemType Directory -Path "$src/fpga_core","$dir/obj" | Out-Null
Write-Output $dir
foreach($name in 'zncc_bank_v10.v','log2_q16_v5.v','zncc11_refine_v6.v') {
    Copy-Item -LiteralPath "$base/fpga_core/$name" -Destination "$src/fpga_core"
}
foreach($name in 'tb_zncc_bank_v10.sv','test_columns.cpp','check_columns.ps1','stage_v10.ps1') {
    Copy-Item -LiteralPath "$PSScriptRoot/$name" -Destination $src
}
(Get-Content -Raw -LiteralPath "$src/fpga_core/zncc11_refine_v6.v").Replace('module zncc11_refine_v6 #(','module zncc11_reference #(') | Set-Content "$src/ref.v" -Encoding utf8NoBOM
Set-V10ZnccBanks $src
$env:PATH='D:/computer/mingw64/bin;D:/cerc01/oss-cad-suite/bin;'+$env:PATH
$env:VERILATOR_ROOT='D:/cerc01/oss-cad-suite/share/verilator'
$inc="$env:VERILATOR_ROOT/include"
Set-Location $dir
Get-ChildItem src -File -Recurse | Get-FileHash | Export-Csv inputs.csv
& verilator_bin.exe --cc --Mdir "$dir/obj" --top-module tb_zncc_bank_v10 -Wno-WIDTH -Wno-MULTIDRIVEN -Wno-DECLFILENAME -Wno-UNOPTFLAT src/tb_zncc_bank_v10.sv src/fpga_core/log2_q16_v5.v src/ref.v src/fpga_core/zncc11_refine_v6.v *> verilate.log
if($LASTEXITCODE){Get-Content verilate.log -Tail 18;throw 'Verilate failed'}
$cpp=(Get-ChildItem obj -File -Filter '*.cpp').FullName
& g++.exe -std=c++17 -O2 -Wno-attributes -I"$dir/obj" -I"$inc" -I"$inc/vltstd" src/test_columns.cpp "$inc/verilated.cpp" "$inc/verilated_threads.cpp" @cpp -lpsapi -o run.exe *> compile.log
if($LASTEXITCODE){Get-Content compile.log -Tail 18;throw 'Compile failed'}
& "$dir/run.exe" *>&1|Tee-Object run.log
if($LASTEXITCODE -or !(Select-String -Quiet '^PASS all cycles' run.log)){throw "Comparison failed with $LASTEXITCODE"}
foreach($row in Import-Csv inputs.csv){
    if((Get-FileHash -LiteralPath $row.Path).Hash -ne $row.Hash){throw 'Modified source'}
}
'PASS'|Set-Content status.txt
