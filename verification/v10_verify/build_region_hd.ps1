param([Parameter(Mandatory)][ValidatePattern('^\d{8}_\d{6}_\d{3}$')][string]$Stage)
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$name="regionhd_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
$d="$root/.sim_out/v10/$name"
$src="$root/.sim_out/pds_v10/$Stage/src"
Write-Output $name
python -s -B -X utf8 "$PSScriptRoot/region_hd_build.py" $name $Stage
if($LASTEXITCODE){throw 'Staging failed'}
$env:PATH="D:/computer/mingw64/bin;D:/cerc01/oss-cad-suite/bin;"+$env:PATH
$env:VERILATOR_ROOT='D:/cerc01/oss-cad-suite/share/verilator'
$vinc="$env:VERILATOR_ROOT/include"
$obj="$d/obj"
$exe="$obj/check.exe"
New-Item -ItemType Directory -Path $obj|Out-Null
$design=Get-Content -LiteralPath "$d/design.json" -Raw|ConvertFrom-Json
$rtl=@($design.rtl.psobject.Properties|ForEach-Object {"$src/$($_.Name)"})
$params=$design.params
if($rtl.Count -ne 23){throw 'Expected 23 sources'}
$warnings=@('-Wno-WIDTH','-Wno-CASEINCOMPLETE','-Wno-UNSIGNED','-Wno-CMPCONST','-Wno-UNUSED','-Wno-UNOPTFLAT','-Wno-DECLFILENAME','-Wno-BLKSEQ','-Wno-LATCH')
Set-Location $d
while((Get-CimInstance Win32_OperatingSystem).FreeVirtualMemory -lt 3500000){Start-Sleep -Seconds 15}
"$(Get-Date -Format o) VERILATE"|Tee-Object "$d/progress.log"
& verilator_bin.exe -DV7_CHECK --cc --Mdir $obj --top-module stereo_vision_top @warnings @params @rtl *> "$d/verilate.log"
if($LASTEXITCODE){Get-Content "$d/verilate.log" -Tail 10;throw 'Verilate failed'}
$cpp=(Get-ChildItem $obj -File -Filter '*.cpp').FullName
while((Get-CimInstance Win32_OperatingSystem).FreeVirtualMemory -lt 2800000){Start-Sleep -Seconds 15}
"$(Get-Date -Format o) COMPILE"|Tee-Object "$d/progress.log" -Append
& g++.exe -Wno-attributes -O2 -std=c++17 -I"$obj" -I"$vinc" -I"$vinc/vltstd" "$d/driver.cpp" "$vinc/verilated.cpp" "$vinc/verilated_threads.cpp" @cpp -lpsapi -o $exe *> "$d/gpp.log"
if($LASTEXITCODE){Get-Content "$d/gpp.log" -Tail 10;throw 'C++ failed'}
(Get-FileHash $exe).Hash|Set-Content "$d/signed.txt" -Encoding ascii
python -s -B -X utf8 "$PSScriptRoot/region_hd_build.py" $name
if($LASTEXITCODE){throw 'Validation failed'}
"$(Get-Date -Format o) DONE"|Tee-Object "$d/progress.log" -Append
