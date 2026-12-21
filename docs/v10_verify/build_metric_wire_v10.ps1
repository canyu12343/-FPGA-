param([ValidatePattern('^([0-9a-f]{64})?$')][string]$Profile='', [switch]$Strip,[switch]$Cell)
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$name="metricwire_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
$d="$root/.sim_out/v10/$name"
Write-Output $name
function Assert-OpticMemory {
    $os=Get-CimInstance Win32_OperatingSystem
    if($os.FreeVirtualMemory -lt 4000000 -or $os.FreePhysicalMemory -lt 1400000){throw "Insufficient memory for single-process Verilator"}
}
Assert-OpticMemory
$extra=@()
if($Profile){$extra+=@('--profile',$Profile)}
if($Strip){$extra+='--strip'}
if($Cell){$extra+='--cell'}
python -s -B -X utf8 "$PSScriptRoot/metric_wire_build_v10.py" stage $name @extra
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
Assert-OpticMemory
"$(Get-Date -Format o) VERILATE"|Tee-Object "$d/progress.log"
& verilator_bin.exe --cc --Mdir $obj --top-module tb_metric_wire_v10 @warnings @rtl *> "$d/verilate.log"
if($LASTEXITCODE){Get-Content "$d/verilate.log" -Tail 10;throw 'Verilate failed'}
$cpp=(Get-ChildItem $obj -File -Filter '*.cpp').FullName
Assert-OpticMemory
"$(Get-Date -Format o) COMPILE"|Tee-Object "$d/progress.log" -Append
& g++.exe -Wno-attributes -O2 -std=c++17 -I"$obj" -I"$vinc" -I"$vinc/vltstd" "$d/src/metric_wire_v10.cpp" "$vinc/verilated.cpp" "$vinc/verilated_threads.cpp" @cpp -lpsapi -o $exe *> "$d/gpp.log"
if($LASTEXITCODE){Get-Content "$d/gpp.log" -Tail 10;throw 'C++ failed'}
(Get-FileHash $exe).Hash|Set-Content "$d/signed.txt" -Encoding ascii
python -s -B -X utf8 "$PSScriptRoot/metric_wire_build_v10.py" verify $name
if($LASTEXITCODE){throw 'Validation failed'}
"$(Get-Date -Format o) DONE"|Tee-Object "$d/progress.log" -Append

