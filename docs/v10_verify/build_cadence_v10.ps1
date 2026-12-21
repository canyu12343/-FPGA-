param([Parameter(Mandatory)][string]$Parent)
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$name="cadence_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
$d="$root/.sim_out/v10/$name"
Write-Output $name
python -s -B -X utf8 "$PSScriptRoot/cadence_v10.py" stage $Parent $name
if($LASTEXITCODE){throw 'Staging failed'}
$env:PATH="D:/computer/mingw64/bin;D:/cerc01/oss-cad-suite/bin;"+$env:PATH
$env:VERILATOR_ROOT='D:/cerc01/oss-cad-suite/share/verilator'
$vinc="$env:VERILATOR_ROOT/include"
$obj="$d/obj"
$exe="$obj/check.exe"
New-Item -ItemType Directory -Path $obj|Out-Null
Set-Location "$d/src"
$rtl=(Get-ChildItem -File -Filter '*.v').FullName
$warnings=@('-Wno-WIDTH','-Wno-CASEINCOMPLETE','-Wno-UNSIGNED','-Wno-CMPCONST','-Wno-UNUSED','-Wno-UNOPTFLAT','-Wno-DECLFILENAME','-Wno-BLKSEQ','-Wno-LATCH','-Wno-PINMISSING')
while((Get-CimInstance Win32_OperatingSystem).FreeVirtualMemory -lt 3000000){Start-Sleep -Seconds 20}
"$(Get-Date -Format o) VERILATE"|Tee-Object "$d/progress.log"
& verilator_bin.exe --cc --Mdir $obj --top-module tb_desk_core_v10 @warnings @rtl *> "$d/verilate.log"
if($LASTEXITCODE){Get-Content "$d/verilate.log" -Tail 10;throw 'Verilate failed'}
$cpp=(Get-ChildItem $obj -File -Filter '*.cpp').FullName
while((Get-CimInstance Win32_OperatingSystem).FreeVirtualMemory -lt 2400000){Start-Sleep -Seconds 20}
"$(Get-Date -Format o) COMPILE"|Tee-Object "$d/progress.log" -Append
& g++.exe -Wno-attributes -O2 -std=c++17 -I"$obj" -I"$vinc" -I"$vinc/vltstd" "$d/src/sim_desk_core_v10.cpp" "$vinc/verilated.cpp" "$vinc/verilated_threads.cpp" @cpp -lpsapi -o $exe *> "$d/gpp.log"
if($LASTEXITCODE){Get-Content "$d/gpp.log" -Tail 10;throw 'C++ failed'}
(Get-FileHash $exe).Hash|Set-Content "$d/signed.txt" -Encoding ascii
python -s -B -X utf8 "$PSScriptRoot/cadence_v10.py" verify $name
if($LASTEXITCODE){throw 'Validation failed'}
"$(Get-Date -Format o) DONE"|Tee-Object "$d/progress.log" -Append
python -s -B -X utf8 "$PSScriptRoot/cadence_v10.py" run $name 1829 4
if($LASTEXITCODE){throw 'Failed cadence test'}
