param([Parameter(Mandatory)][string]$Parent,[Parameter(Mandatory)][string]$Chart)
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$name="pinpack_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
$d="$root/.sim_out/v10/$name"
Write-Output $name
python -B -s -X utf8 "$PSScriptRoot/row_pack_pins.py" stage $name $Parent $Chart
if($LASTEXITCODE){throw 'Staging failed'}
$env:PATH='D:/computer/mingw64/bin;D:/cerc01/oss-cad-suite/bin;'+$env:PATH
$env:VERILATOR_ROOT='D:/cerc01/oss-cad-suite/share/verilator'
$inc="$env:VERILATOR_ROOT/include"
New-Item -ItemType Directory -Path "$d/obj"|Out-Null
Set-Location $d
$rtl=(Get-ChildItem src -Filter '*.v' -File).FullName
& verilator_bin.exe --cc --Mdir "$d/obj" --top-module tb_pace_v10 -Wno-WIDTH -Wno-MULTIDRIVEN -Wno-DECLFILENAME src/tb_pace_v10.sv @rtl *> verilate.log
if($LASTEXITCODE){Get-Content verilate.log -Tail 18;throw 'Verilate failed'}
$cpp=(Get-ChildItem obj -File -Filter '*.cpp').FullName
& g++.exe -std=c++17 -O3 -Wno-attributes -I"$d/obj" -I"$inc" -I"$inc/vltstd" src/row_pack_pins.cpp "$inc/verilated.cpp" "$inc/verilated_threads.cpp" @cpp -lpsapi -o check.exe *> compile.log
if($LASTEXITCODE){Get-Content compile.log -Tail 18;throw 'Compile failed'}
(Get-FileHash "$d/check.exe").Hash|Set-Content "$d/signed.txt" -Encoding ascii
python -B -s -X utf8 "$PSScriptRoot/row_pack_pins.py" test $name
if($LASTEXITCODE){throw 'Pin test failed'}
