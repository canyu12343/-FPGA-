param([Parameter(Mandatory)][ValidatePattern('^cloud_\d{8}_\d{6}_\d{6}_s[123]$')][string]$Run)
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$source="$root/.sim_out/pds_v10/$Run/pin_trial/src"
if(!(Test-Path -LiteralPath "$source/depth_profile.vh")){throw 'Use a staged E99 trial'}
$d="$root/.sim_out/v11/surface_$(Get-Date -Format yyyyMMdd_HHmmss_ffffff)"
function Assert-OpticMemory {
    $os=Get-CimInstance Win32_OperatingSystem
    if($os.FreeVirtualMemory -lt 4000000 -or $os.FreePhysicalMemory -lt 1400000){throw "Insufficient memory for single-process Verilator"}
}
Assert-OpticMemory
$oss=if($env:PG200_OSS){$env:PG200_OSS}else{'D:/cerc01/oss-cad-suite'}
$mingw=if($env:PG200_MINGW){$env:PG200_MINGW}else{'D:/computer/mingw64/bin'}
$env:PATH="$mingw;$oss/bin;"+$env:PATH
$env:VERILATOR_ROOT="$oss/share/verilator"
$vinc="$env:VERILATOR_ROOT/include"
$obj="$d/obj"
$exe="$obj/surface.exe"
New-Item -ItemType Directory -Path $obj|Out-Null
Set-Location $source
$rtl=foreach($n in 'scene_gate_v11','frontier_locator_v10','frontier_ccl_v10','rank_v11','xyz8_v12'){
    (Resolve-Path -LiteralPath "$source/$n.v").Path
}
$rtl += "$PSScriptRoot/tb_surface_replay.sv"
$warnings=@('-Wno-WIDTH','-Wno-CASEINCOMPLETE','-Wno-UNSIGNED','-Wno-CMPCONST','-Wno-UNUSED','-Wno-UNOPTFLAT','-Wno-DECLFILENAME','-Wno-BLKSEQ','-Wno-LATCH','-Wno-PINMISSING')
Assert-OpticMemory
"$(Get-Date -Format o) VERILATE"|Tee-Object "$d/progress.log"
& verilator_bin.exe --cc --Mdir $obj --top-module tb_surface_replay @warnings @rtl *> "$d/verilate.log"
if($LASTEXITCODE){Get-Content "$d/verilate.log" -Tail 10;throw 'Verilate failed'}
$cpp=(Get-ChildItem $obj -File -Filter '*.cpp').FullName
Assert-OpticMemory
"$(Get-Date -Format o) COMPILE"|Tee-Object "$d/progress.log" -Append
& g++.exe -Wno-attributes -O2 -march=native -std=c++17 -I"$obj" -I"$vinc" -I"$vinc/vltstd" "$PSScriptRoot/surface_replay.cpp" "$vinc/verilated.cpp" "$vinc/verilated_threads.cpp" @cpp -lpsapi -o $exe *> "$d/gpp.log"
if($LASTEXITCODE){Get-Content "$d/gpp.log" -Tail 10;throw 'C++ failed'}
(Get-FileHash $exe).Hash|Set-Content "$d/signed.txt" -Encoding ascii
$inputs=@($rtl)+@("$source/stereo_vision_top.v","$source/contest_path_v9.v","$PSScriptRoot/surface_replay.cpp",$PSCommandPath,$exe)
$entries=foreach($item in $inputs){
    [pscustomobject]@{file=[IO.Path]::GetRelativePath($root,$item); sha=(Get-FileHash -LiteralPath $item).Hash}
}
[pscustomobject]@{stage=$Run; entries=$entries} | ConvertTo-Json -Depth 5 | Set-Content "$d/lock.json" -Encoding ascii
"$(Get-Date -Format o) DONE $d"|Tee-Object "$d/progress.log" -Append
