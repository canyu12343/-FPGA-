param([switch]$Smoke)
$ErrorActionPreference='Stop'
Set-Location "$PSScriptRoot/../.."
$env:PATH='D:/computer/mingw64/bin;D:/cerc01/oss-cad-suite/bin;'+$env:PATH
$env:VERILATOR_ROOT='D:/cerc01/oss-cad-suite/share/verilator'
$inc="$env:VERILATOR_ROOT/include"
$d="$PWD/.sim_out/v9/native_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -ItemType Directory "$d/src","$d/obj" | Out-Null
Write-Output $d
$src=Get-Content hardware/pds_board_vga64/io_v9/sources.txt | Where-Object {$_ -notlike '*/io_clocks_v8.v'}
$src+=@("verification/v9_verify/tb_native_stream_v9.sv","verification/v9_verify/sim_native_v9.cpp","verification/v9_verify/run_native_stream.ps1")
foreach($f in $src){Copy-Item -LiteralPath $f -Destination "$d/src"}
Get-FileHash -Path $src | Export-Csv "$d/hashes.csv"
Set-Location $d
$files=(Get-ChildItem "$d/src" -Filter "*.v" -File).FullName
verilator_bin.exe --cc --Mdir "$d/obj" --top-module tb_native_stream_v9 -Wno-WIDTH -Wno-CASEINCOMPLETE -Wno-UNSIGNED -Wno-CMPCONST -Wno-UNUSED -Wno-DECLFILENAME -Wno-BLKSEQ -Wno-PINMISSING -Wno-MULTIDRIVEN src/tb_native_stream_v9.sv @files *>&1 | Tee-Object verilate.log
if($LASTEXITCODE){throw 'verilation'}
$cpp=(Get-ChildItem "$d/obj" -Filter "*.cpp" -File).FullName
g++.exe -std=c++17 -O2 -Wno-attributes -I"$d/obj" -I"$inc" -I"$inc/vltstd" src/sim_native_v9.cpp "$inc/verilated.cpp" "$inc/verilated_threads.cpp" @cpp -lpsapi -o run.exe *>&1 | Tee-Object compile.log
if($LASTEXITCODE){throw 'compilation'}
$matrix=@('4 3100 63400 0')
if(!$Smoke){$matrix+=@('6 3100 63200 1','5 -3100 66500 0','5 0 142300 0','5 1200 350000 0','7 -3000 64600 2','6 0 63200 3','5 3080 63200 4','4 -3160 66600 5')}
$failed=0
foreach($case in $matrix){
    $params=$case.Split(' ')
    $label=$case.Replace(' ','_')
    Write-Output $label
    & "$d/run.exe" @params *>&1 | Tee-Object "$d/$label.log"
    if($LASTEXITCODE){$failed++}
    if($failed -ge 2){break}
}
"failed=$failed" | Set-Content "$d/status.txt"
if($failed){throw 'RTL failed'}
