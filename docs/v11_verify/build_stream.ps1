param([Parameter(Mandatory)][ValidatePattern('^axial_\d{8}_\d{6}_\d{6}_s[123]$')][string]$Run)
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$source="$root/.sim_out/pds_v10/$Run/pin_trial/src"
if(!(Test-Path -LiteralPath "$source/depth_profile.vh")){throw 'Use a staged E98 trial'}
$d="$root/.sim_out/v11/replay_$(Get-Date -Format yyyyMMdd_HHmmss_ffffff)"
function Assert-OpticMemory {
    $os=Get-CimInstance Win32_OperatingSystem
    if($os.FreeVirtualMemory -lt 4000000 -or $os.FreePhysicalMemory -lt 1400000){throw "Insufficient memory for single-process Verilator"}
}
Assert-OpticMemory
[Diagnostics.Process]::GetCurrentProcess().PriorityClass='BelowNormal'
$oss=if($env:PG200_OSS){$env:PG200_OSS}else{'D:/cerc01/oss-cad-suite'}
$mingw=if($env:PG200_MINGW){$env:PG200_MINGW}else{'D:/computer/mingw64/bin'}
$env:PATH="$mingw;$oss/bin;"+$env:PATH
$env:VERILATOR_ROOT="$oss/share/verilator"
$vinc="$env:VERILATOR_ROOT/include"
$obj="$d/obj"
$exe="$obj/metric.exe"
New-Item -ItemType Directory -Path $obj|Out-Null
# Generate a private, binary stdio front end for the sealed cycle driver.
# No behavioural model, stimulus timing or pixel validation is changed.
$base="$PSScriptRoot/metric_core.cpp"
$raw=[IO.File]::ReadAllText($base).Replace("`r`n","`n")
$from=$raw.IndexOf('    if (argc!=3)')
$to=$raw.IndexOf('    VerilatedContext ctx;')
if($from -lt 0 -or $to -le $from){throw 'Unknown driver'}
$io=@'
    if (argc!=1 || _setmode(_fileno(stdin),_O_BINARY)<0 ||
        _setmode(_fileno(stdout),_O_BINARY)<0) return 2;
    FILE* src=stdin;
    FILE* out=stdout;
'@
$binary=$raw.Substring(0,$from)+$io+"`n"+$raw.Substring($to)
$binary=$binary.Replace('#include <sys/stat.h>',"#include <fcntl.h>`n#include <io.h>")
$binary=$binary.Replace('printf("PASS frame=', 'fprintf(stderr,"PASS frame=')
$binary=$binary.Replace('fflush(stdout);','fflush(stderr);')
$wrapper="$d/stream_core.cpp"
[IO.File]::WriteAllText($wrapper,$binary,[Text.UTF8Encoding]::new($false))
Set-Location $source
$rtl=(Get-ChildItem -File -Filter '*.v').FullName
$rtl += "$PSScriptRoot/tb_metric_core.sv"
$warnings=@('-Wno-WIDTH','-Wno-CASEINCOMPLETE','-Wno-UNSIGNED','-Wno-CMPCONST','-Wno-UNUSED','-Wno-UNOPTFLAT','-Wno-DECLFILENAME','-Wno-BLKSEQ','-Wno-LATCH','-Wno-PINMISSING')
Assert-OpticMemory
"$(Get-Date -Format o) VERILATE"|Tee-Object "$d/progress.log"
& verilator_bin.exe --cc --Mdir $obj --top-module tb_metric_core @warnings @rtl *> "$d/verilate.log"
if($LASTEXITCODE){Get-Content "$d/verilate.log" -Tail 10;throw 'Verilate failed'}
$cpp=(Get-ChildItem $obj -File -Filter '*.cpp').FullName
Assert-OpticMemory
"$(Get-Date -Format o) COMPILE"|Tee-Object "$d/progress.log" -Append
& g++.exe -Wno-attributes -O3 -march=native -std=c++17 -I"$obj" -I"$vinc" -I"$vinc/vltstd" $wrapper "$vinc/verilated.cpp" "$vinc/verilated_threads.cpp" @cpp -lpsapi -o $exe *> "$d/gpp.log"
if($LASTEXITCODE){Get-Content "$d/gpp.log" -Tail 10;throw 'C++ failed'}
(Get-FileHash $exe).Hash|Set-Content "$d/signed.txt" -Encoding ascii
$inputs=@($rtl)+@("$source/depth_profile.vh",$base,$wrapper,$PSCommandPath,$exe)
$entries=foreach($item in $inputs){
    [pscustomobject]@{file=[IO.Path]::GetRelativePath($root,$item); sha=(Get-FileHash -LiteralPath $item).Hash}
}
[pscustomobject]@{stage=$Run; entries=$entries} | ConvertTo-Json -Depth 5 | Set-Content "$d/lock.json" -Encoding ascii
"$(Get-Date -Format o) DONE $d"|Tee-Object "$d/progress.log" -Append
