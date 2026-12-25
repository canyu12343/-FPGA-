# V9 reference and V10 alternatives receive identical event traces.
$ErrorActionPreference='Stop'
$base=(Resolve-Path "$PSScriptRoot/../..").Path
$d="$base/.sim_out/v10/board_io_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -ItemType Directory -Path "$d/src","$d/obj"|Out-Null
Write-Output $d
$env:PATH='D:/computer/mingw64/bin;D:/cerc01/oss-cad-suite/bin;'+$env:PATH
$env:VERILATOR_ROOT='D:/cerc01/oss-cad-suite/share/verilator'
$inc="$env:VERILATOR_ROOT/include"
$inputs=@('verification/v10_verify/tb_board_io_v10.sv','verification/v10_verify/board_io_v10.cpp','verification/v10_verify/check_board_io.ps1',
 'hardware/pds_board_vga64/contest_v9/contest_crc_v9.v','hardware/pds_board_vga64/contest_v9/contest_mac_v9.v',
 'hardware/pds_board_vga64/contest_v9/contest_queue_v9.v','hardware/pds_board_vga64/contest_v9/contest_view_v9.v',
 'hardware/pds_board_vga64/contest_v10/contest_queue_v10.v','hardware/pds_board_vga64/contest_v10/contest_view_v10.v')
foreach($f in $inputs){Copy-Item -LiteralPath "$base/$f" -Destination "$d/src"}
Set-Location $d
Get-ChildItem src -File|Get-FileHash|Export-Csv hashes.csv
$rtl=(Get-ChildItem src -Filter '*.v' -File).FullName
& verilator_bin.exe --cc --Mdir "$d/obj" --top-module tb_board_io_v10 -Wno-WIDTH -Wno-MULTIDRIVEN -Wno-DECLFILENAME src/tb_board_io_v10.sv @rtl *> verilate.log
if($LASTEXITCODE){Get-Content verilate.log -Tail 18;throw 'Verilate failed'}
$cpp=(Get-ChildItem obj -File -Filter '*.cpp').FullName
& g++.exe -std=c++17 -O3 -Wno-attributes -I"$d/obj" -I"$inc" -I"$inc/vltstd" src/board_io_v10.cpp "$inc/verilated.cpp" "$inc/verilated_threads.cpp" @cpp -lpsapi -o run.exe *> compile.log
if($LASTEXITCODE){Get-Content compile.log -Tail 18;throw 'Compile failed'}
& "$d/run.exe" *>&1 |Tee-Object run.log
if($LASTEXITCODE -or !(Select-String -Quiet '^PASS all cycles' run.log)){throw 'Compared outputs differ'}
foreach($row in Import-Csv hashes.csv){
    if((Get-FileHash -LiteralPath $row.Path).Hash -ne $row.Hash){throw 'Modified source'}
}
'PASS'|Set-Content status.txt
