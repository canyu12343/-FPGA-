# Resume a previously staged but never launched PDS job. Do not overwrite any result.
param([Parameter(Mandatory)][ValidatePattern('^(board_\d{8}_\d{6}_\d{3}_s[123]|\d{8}_\d{6}_\d{3})$')][string]$Run,
      [int[]]$WaitPid=@(),[switch]$Check)
$ErrorActionPreference='Stop'
$base=(Resolve-Path "$PSScriptRoot/../..").Path
$d=(Resolve-Path "$base/.sim_out/pds_v10/$Run").Path
if(!$Check){
    foreach($p in $WaitPid){ if(Get-Process -Id $p -ErrorAction SilentlyContinue){ Wait-Process -Id $p -ErrorAction SilentlyContinue } }
    while((Get-Process pds_shell -ErrorAction SilentlyContinue) -or (Get-CimInstance Win32_OperatingSystem).FreeVirtualMemory -lt 5500000){
        Start-Sleep -Seconds 20
    }
}
if(Get-ChildItem $d -Filter '*-*.log' -File){throw 'Contains prior results'}
if((Test-Path "$d/build.log") -or ((Test-Path "$d/status.log") -and (Select-String -Path "$d/status.log" -Pattern 'START|FAILED|DONE' -Quiet))){throw 'Already started'}
if((Get-PSDrive D).Free -lt 10GB){throw 'Not enough space'}
Set-Location $d
$board=$Run.StartsWith('board_')
if($board){
    python -s -B -X utf8 "$PSScriptRoot/board_stage.py" $Run
    if($LASTEXITCODE){throw 'Unverified board source'}
    $env:GBE_V9_SEED=$Run.Substring($Run.Length-1)
    $log="$d/build.log"
    $tcl="$d/src/build.tcl"
    $tag='V10_BOARD_TIMING_COMPLETE'
    $label=$Run
    $id=$Run
    $rtr="$d/prj_tasks/pnr_1/report_timing/contest_board_v9.rtr"
}else{
    $cfg=Get-Content "$d/strategy.json" -Raw | ConvertFrom-Json
    if($cfg.run -ne $Run -or $cfg.seeds.Count -ne 1 -or $cfg.seeds[0] -notin @(1,2,3) -or $cfg.period_ps -notin @(8800,9500)){throw 'Unexpected build'}
    $entries=Import-Csv "$d/sources.csv"
    $files=Get-ChildItem "$d/src" -File -Recurse
    if($entries.Count -ne $files.Count -or $files.Count -lt 16){throw 'Changed input count'}
    $expected=@{}
    foreach($e in $entries){$expected.Add($e.Path,$e.Hash)}
    foreach($f in $files){
        if($expected[$f.FullName] -ne (Get-FileHash -LiteralPath $f.FullName).Hash){throw "Input mismatch $($f.Name)"}
    }
    $env:V7_OUT_ROOT=$d.Replace('\','/')
    $env:V7_SYN_ONLY='0'
    $env:V7_MODE='720p96_ii1_v7'
    $env:V7_TAG=''
    $env:V7_SEED=[string]$cfg.seeds[0]
    $env:V7_CLOCK_NS=($cfg.period_ps/1000.0).ToString('F3',[System.Globalization.CultureInfo]::InvariantCulture)
    $ns=$env:V7_CLOCK_NS.Replace('.','p')
    $log="$d/ii1-$($env:V7_SEED).log"
    $tcl="$d/src/build_v7.tcl"
    $tag='PDS v7 BUILD DONE'
    $label="$($cfg.design) $($env:V7_SEED)"
    $id=$env:V7_SEED
    $rtr="$d/$($env:V7_MODE)_s$($env:V7_SEED)_$($ns)ns/prj_tasks/pnr_1/report_timing/v6_top_inst.rtr"
}
if($Check){"Verified waiting job $Run";exit 0}
if((Test-Path $log) -or (Test-Path $rtr) -or (Get-Process pds_shell -ErrorAction SilentlyContinue)){throw 'Busy or existing report'}
"$(Get-Date -Format o) START $label"|Tee-Object "$d/status.log" -Append
& 'D:/PDS_2025.2/PDS_2025.2-ads/bin/pds_shell.exe' -file $tcl.Replace('\','/') *> $log
if($LASTEXITCODE -or !(Test-Path $rtr) -or !(Select-String -Path $log -Pattern $tag -Quiet)){throw 'PDS failed'}
$result=(Select-String -Path $rtr -Pattern 'Design Summary' | Select-Object -First 1).Line
"$(Get-Date -Format o) DONE $id $result" | Tee-Object "$d/status.log" -Append
if($result -notmatch 'All Constraints Met' -or (Select-String 'Adm-4096|^E:' $log -Quiet)){exit 1}
