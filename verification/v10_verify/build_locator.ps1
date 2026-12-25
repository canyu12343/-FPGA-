param([switch]$Support,[switch]$Vga)
$ErrorActionPreference='Stop'
$base=(Resolve-Path "$PSScriptRoot/../..").Path
$dir="$base/.sim_out/v10/locator_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -ItemType Directory -Path "$dir/src","$dir/obj" | Out-Null
Write-Output $dir
$names=@('ccl_3d_locator.v','plane_gate_v5.v')
$flags=@()
if($Support){$names+='ccl_support_v10.v';$flags+='-DV10_SUPPORT'}
$w=1280;$h=720
if($Vga){$w=640;$h=480;$flags+=@('-GW=640','-GH=480','-GFX=586','-GFY=586','-GCX=320','-GCY=240','-GFB=1125120')}
foreach($n in $names){Copy-Item -LiteralPath "$base/hardware/fpga_core/$n" -Destination "$dir/src"}
foreach($n in 'tb_locator_v10.v','sim_locator_v10.cpp','build_locator.ps1'){Copy-Item -LiteralPath "$PSScriptRoot/$n" -Destination "$dir/src"}
$env:PATH='D:/computer/mingw64/bin;D:/cerc01/oss-cad-suite/bin;'+$env:PATH
$env:VERILATOR_ROOT='D:/cerc01/oss-cad-suite/share/verilator'
$inc="$env:VERILATOR_ROOT/include"
Set-Location $dir
Get-ChildItem src -File | Get-FileHash | Export-Csv inputs.csv
$rtl=(Get-ChildItem src -File -Filter '*.v').FullName
$flags|Set-Content flags.txt
& verilator_bin.exe --cc --Mdir "$dir/obj" --top-module tb_locator_v10 -Wno-WIDTH -Wno-PINMISSING -Wno-UNSIGNED -Wno-CMPCONST -Wno-CASEINCOMPLETE -Wno-UNOPTFLAT @flags @rtl *> verilate.log
if($LASTEXITCODE){Get-Content verilate.log -Tail 16;throw 'Verilate failed'}
$cpp=(Get-ChildItem obj -File -Filter '*.cpp').FullName
& g++.exe -std=c++17 -O2 -Wno-attributes "-DTEST_W=$w" "-DTEST_H=$h" -I"$dir/obj" -I"$inc" -I"$inc/vltstd" src/sim_locator_v10.cpp "$inc/verilated.cpp" "$inc/verilated_threads.cpp" @cpp -lpsapi -o run.exe *> compile.log
if($LASTEXITCODE){Get-Content compile.log -Tail 16;throw 'Compile failed'}
foreach($row in Import-Csv inputs.csv){
    if((Get-FileHash -LiteralPath $row.Path).Hash -ne $row.Hash){throw 'Modified source'}
}
Get-FileHash -LiteralPath "$dir/run.exe"|Export-Csv binary.csv
'PASS'|Set-Content status.txt
