# Independent TRAIN replay. Only signed PnR design bytes are compiled.
param([switch]$StageOnly)
$ErrorActionPreference='Stop'
$me=Get-Process -Id $PID
$me.PriorityClass='BelowNormal'
$me.ProcessorAffinity=0x200
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$veril="D:/cerc01/oss-cad-suite/bin/verilator_bin.exe"
$vinc="D:/cerc01/oss-cad-suite/share/verilator/include"
$gpp="D:/computer/mingw64/bin/g++.exe"
$env:PATH="D:/computer/mingw64/bin;D:/cerc01/oss-cad-suite/bin;"+$env:PATH
$env:VERILATOR_ROOT="D:/cerc01/oss-cad-suite/share/verilator"
$name="rtl_pairs_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
$d="$root/.sim_out/v10/$name"
Write-Output $name
python -s -B -X utf8 "$PSScriptRoot/rtl_pairs_v10.py" $name
if($LASTEXITCODE){throw 'TRAIN or RTL preparation failed'}
$index=Get-Content "$d/index.json" -Raw|ConvertFrom-Json
$rtl=@($index.rtl.psobject.Properties | ForEach-Object Name)
$params=$index.params
if($rtl.Count -ne 23 -or $index.rows.Count -ne 84){throw 'incomplete manifest'}
if($StageOnly){exit 0}
while((Get-CimInstance Win32_OperatingSystem).FreeVirtualMemory -lt 3MB){Start-Sleep -Seconds 60}
if((Get-PSDrive D).Free -lt 6GB){throw 'Insufficient disk space'}
Set-Location "$d/src"
$obj="$d/veril"
New-Item -ItemType Directory -Path $obj|Out-Null
$warnings=@('-Wno-WIDTH','-Wno-CASEINCOMPLETE','-Wno-UNSIGNED','-Wno-CMPCONST','-Wno-UNUSED','-Wno-UNOPTFLAT','-Wno-DECLFILENAME','-Wno-BLKSEQ','-Wno-LATCH')
"$(Get-Date -Format o) VERILATE"|Tee-Object "$d/progress.log"
& $veril -DV7_CHECK --cc --Mdir $obj --top-module stereo_vision_top @warnings @params $rtl *> "$d/verilate.log"
if($LASTEXITCODE -ne 0){throw 'Verilator failed'}
$cpp=Get-ChildItem -Path $obj -Filter "*.cpp"|ForEach-Object FullName
$exe="$obj/check.exe"
"$(Get-Date -Format o) COMPILE"|Tee-Object "$d/progress.log" -Append
& $gpp -Wno-attributes -O2 -std=c++17 -I"$obj" -I"$vinc" -I"$vinc/vltstd" "$d/src/driver.cpp" "$vinc/verilated.cpp" "$vinc/verilated_threads.cpp" $cpp -lpsapi -o $exe *> "$d/gpp.log"
if($LASTEXITCODE -ne 0){throw 'C++ compilation failed'}
"$(Get-Date -Format o) SIMULATE"|Tee-Object "$d/progress.log" -Append
& $exe 84 $d *>&1|Tee-Object "$d/run.log"
if($LASTEXITCODE -ne 0){throw 'Simulation failed'}
"$(Get-Date -Format o) CHECK"|Tee-Object "$d/progress.log" -Append
python -s -B -X utf8 "$PSScriptRoot/rtl_pairs_v10.py" $name check
if($LASTEXITCODE){throw 'Replay checks failed'}
"$(Get-Date -Format o) DONE"|Tee-Object "$d/progress.log" -Append
