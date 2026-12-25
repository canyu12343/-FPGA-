# Rehearse signed full-frame stimulus with independent hint completion.
param([Parameter(Mandatory)][string]$Stage,[Parameter(Mandatory)][string]$InputRun,
      [switch]$Smoke,[int]$WaitInputPid=0)
$ErrorActionPreference='Stop'
$me=Get-Process -Id $PID
$me.PriorityClass='BelowNormal'
$me.ProcessorAffinity=0x4000
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$env:PATH="D:/computer/mingw64/bin;D:/cerc01/oss-cad-suite/bin;"+$env:PATH
$env:VERILATOR_ROOT="D:/cerc01/oss-cad-suite/share/verilator"
$vinc="$env:VERILATOR_ROOT/include"
$name="attached_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
$d="$root/.sim_out/v10/$name"
Write-Output $name
python -s -B -X utf8 "$PSScriptRoot/attached_replay.py" stage $name $Stage
if($LASTEXITCODE){throw 'Different RTL'}
$index=Get-Content "$d/design.json" -Raw|ConvertFrom-Json
$rtl=@($index.rtl.psobject.Properties | ForEach-Object Name)
$params=$index.params
if($rtl.Count -ne 23){throw 'Wrong RTL set'}
while((Get-CimInstance Win32_OperatingSystem).FreeVirtualMemory -lt 3MB){Start-Sleep -Seconds 60}
if((Get-PSDrive D).Free -lt 6GB){throw 'Insufficient disk space'}
Set-Location "$d/src"
$obj="$d/veril"
New-Item -ItemType Directory -Path $obj|Out-Null
$warnings=@('-Wno-WIDTH','-Wno-CASEINCOMPLETE','-Wno-UNSIGNED','-Wno-CMPCONST','-Wno-UNUSED','-Wno-UNOPTFLAT','-Wno-DECLFILENAME','-Wno-BLKSEQ','-Wno-LATCH','-Wno-PINMISSING')
"$(Get-Date -Format o) VERILATE"|Tee-Object "$d/progress.log"
& verilator_bin.exe -DV7_CHECK --cc --Mdir $obj --top-module stereo_vision_top @warnings @params $rtl *> "$d/verilate.log"
if($LASTEXITCODE -ne 0){throw 'Verilator failed'}
$cpp=Get-ChildItem -Path $obj -Filter "*.cpp"|ForEach-Object FullName
$exe="$obj/check.exe"
"$(Get-Date -Format o) COMPILE"|Tee-Object "$d/progress.log" -Append
& g++.exe -Wno-attributes -O2 -std=c++17 -I"$obj" -I"$vinc" -I"$vinc/vltstd" "$d/src/attached.cpp" "$vinc/verilated.cpp" "$vinc/verilated_threads.cpp" $cpp -lpsapi -o $exe *> "$d/gpp.log"
if($LASTEXITCODE -ne 0){throw 'C++ compilation failed'}
if($WaitInputPid -and (Get-Process -Id $WaitInputPid -ErrorAction SilentlyContinue)){
    "$(Get-Date -Format o) WAIT $WaitInputPid"|Tee-Object "$d/progress.log" -Append
    Wait-Process -Id $WaitInputPid -ErrorAction SilentlyContinue
}
$n=if($Smoke){4}else{84}
"$(Get-Date -Format o) PREPARE"|Tee-Object "$d/progress.log" -Append
python -s -B -X utf8 "$PSScriptRoot/attached_replay.py" inputs $name $InputRun $n
if($LASTEXITCODE){throw 'Replay source mismatch'}
"$(Get-Date -Format o) SIMULATE"|Tee-Object "$d/progress.log" -Append
& $exe $n $d *>&1|Tee-Object "$d/run.log"
if($LASTEXITCODE -ne 0){throw "Failed replay, code $LASTEXITCODE"}
"$(Get-Date -Format o) CHECK"|Tee-Object "$d/progress.log" -Append
python -s -B -X utf8 "$PSScriptRoot/attached_check.py" $name
if($LASTEXITCODE){throw 'Integrated checks failed'}
"$(Get-Date -Format o) DONE"|Tee-Object "$d/progress.log" -Append
