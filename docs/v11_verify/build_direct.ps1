param([Parameter(Mandatory)][ValidatePattern('^(?:screen|swift)_\d{8}_\d{6}_\d{6}_s[123]$')][string]$Run)
$ErrorActionPreference='Stop'
[Diagnostics.Process]::GetCurrentProcess().PriorityClass='BelowNormal'
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$d="$root/.sim_out/pds_v10/$Run/direct_pins"
if(!$env:PG200_LOCAL_IP -or !$env:PG200_LOCAL_MAC){throw 'Use the wired build launcher'}
if(Test-Path -LiteralPath $d){throw 'Pin trial already exists'}
function Assert-OpticMemory {
    # Other development tools can temporarily occupy the machine. Do
    # not write partial new build inputs or launch a compiler in that window.
    $limit=(Get-Date).AddMinutes(85)
    do {
        $os=Get-CimInstance Win32_OperatingSystem
        if($os.FreeVirtualMemory -ge 4000000 -and $os.FreePhysicalMemory -ge 1400000){return}
        if((Get-Date) -gt $limit){throw "Insufficient memory for single-process Verilator"}
        Start-Sleep -Seconds 5
    }while($true)
}
Assert-OpticMemory
python -s -B -X utf8 "$PSScriptRoot/direct_pins.py" stage $Run
if($LASTEXITCODE){throw 'Staging failed'}
$oss=if($env:PG200_OSS){$env:PG200_OSS}else{'D:/cerc01/oss-cad-suite'}
$mingw=if($env:PG200_MINGW){$env:PG200_MINGW}else{'D:/computer/mingw64/bin'}
$env:PATH="$mingw;$oss/bin;"+$env:PATH
$env:VERILATOR_ROOT="$oss/share/verilator"
$vinc="$env:VERILATOR_ROOT/include"
$obj="$d/obj"
$exe="$obj/check.exe"
New-Item -ItemType Directory -Path $obj|Out-Null
Set-Location "$d/src"
$rtl=(Get-ChildItem -File -Filter '*.v').FullName
$warnings=@('-Wno-WIDTH','-Wno-CASEINCOMPLETE','-Wno-UNSIGNED','-Wno-CMPCONST','-Wno-UNUSED','-Wno-UNOPTFLAT','-Wno-DECLFILENAME','-Wno-BLKSEQ','-Wno-LATCH','-Wno-PINMISSING')
Assert-OpticMemory
"$(Get-Date -Format o) VERILATE"|Tee-Object "$d/progress.log"
& verilator_bin.exe --cc --Mdir $obj --top-module tb_dvp_v11 @warnings @rtl *> "$d/verilate.log"
if($LASTEXITCODE){Get-Content "$d/verilate.log" -Tail 10;throw 'Verilate failed'}
$cpp=(Get-ChildItem $obj -File -Filter '*.cpp').FullName
Assert-OpticMemory
"$(Get-Date -Format o) COMPILE"|Tee-Object "$d/progress.log" -Append
& g++.exe -Wno-attributes -O2 -std=c++17 -I"$obj" -I"$vinc" -I"$vinc/vltstd" "$d/src/dvp_clock.cpp" "$vinc/verilated.cpp" "$vinc/verilated_threads.cpp" @cpp -lpsapi -o $exe *> "$d/gpp.log"
if($LASTEXITCODE){Get-Content "$d/gpp.log" -Tail 10;throw 'C++ failed'}
(Get-FileHash $exe).Hash|Set-Content "$d/signed.txt" -Encoding ascii
python -s -B -X utf8 "$PSScriptRoot/direct_pins.py" compiled $Run
if($LASTEXITCODE){throw 'Validation failed'}
"$(Get-Date -Format o) DONE"|Tee-Object "$d/progress.log" -Append
Assert-OpticMemory
python -s -B -X utf8 -u "$PSScriptRoot/direct_pins.py" execute $Run
if($LASTEXITCODE){throw 'Independent HDMI test failed'}
"$(Get-Date -Format o) VERIFIED"|Tee-Object "$d/progress.log" -Append
