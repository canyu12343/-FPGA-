param([ValidateSet('vga','small','hd')][string]$Size='vga')
$ErrorActionPreference='Stop'
$w,$h=switch($Size){'vga'{640,480}'hd'{1280,720}'small'{37,23}}
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$d="$root/.sim_out/v10/frontier_${Size}_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
Write-Output $d
$src=New-Item -ItemType Directory -Path "$d/src"
$files=@("$root/hardware/fpga_core/frontier_ccl_v10.v","$root/hardware/fpga_core/frontier_locator_v10.v","$PSScriptRoot/frontier_pipe_v10.cpp",$PSCommandPath)
foreach($p in $files){Copy-Item -LiteralPath $p -Destination $src}
Get-ChildItem $src -File|Get-FileHash|Export-Csv "$d/files.csv"
$env:PATH='D:/computer/mingw64/bin;D:/cerc01/oss-cad-suite/bin;'+$env:PATH
$env:VERILATOR_ROOT='D:/cerc01/oss-cad-suite/share/verilator'
$inc="$env:VERILATOR_ROOT/include"
Set-Location $d
while ((Get-CimInstance Win32_OperatingSystem).FreeVirtualMemory -lt 3800000){Start-Sleep -Seconds 15}
$flags=@("-GIMG_W=$w","-GIMG_H=$h",'-GUSE_PLANE_SUB=1','-GFB_MM_Q4=1140122')
$flags|Set-Content -Encoding ascii flags.txt
& verilator_bin.exe --cc --Mdir "$d/obj" --top-module frontier_locator_v10 -Wno-WIDTH -Wno-UNUSED -Wno-UNSIGNED -Wno-CMPCONST -Wno-PINCONNECTEMPTY --unroll-count 1600 @flags src/frontier_ccl_v10.v src/frontier_locator_v10.v *> verilate.log
if($LASTEXITCODE){Get-Content verilate.log -Tail 16;throw 'Verilate failed'}
$cpp=(Get-ChildItem obj -File -Filter '*.cpp').FullName
& g++.exe -std=c++17 -O2 -Wno-attributes "-DTEST_W=$w" "-DTEST_H=$h" -I"$d/obj" -I"$inc" -I"$inc/vltstd" src/frontier_pipe_v10.cpp "$inc/verilated.cpp" "$inc/verilated_threads.cpp" @cpp -lpsapi -o check.exe *> compile.log
if($LASTEXITCODE){Get-Content compile.log -Tail 16;throw 'Compile failed'}
foreach($row in Import-Csv files.csv){
    if((Get-FileHash -LiteralPath $row.Path).Hash -ne $row.Hash){throw 'Modified source'}
}
(Get-FileHash -LiteralPath check.exe).Hash|Set-Content -Encoding ascii signed.txt
Write-Output "PASS $w $h"
