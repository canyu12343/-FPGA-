# Independent D96 timing experiment. Only the isolated snapshots get patched.
param(
 [ValidateSet('quartet','octet','thermo','winner','split')][string]$Design='octet',
 [int[]]$Seeds=@(3),[ValidateRange(7500,11000)][int]$PeriodPs=9000,
 [ValidateRange(8,128)][int]$Fanout=32,[switch]$Vertical,
 [switch]$RemapStore,[switch]$LocalBanks,[switch]$StageOnly,[int]$WaitPid=0,
 [switch]$HintsV10)
$ErrorActionPreference='Stop'
. "$PSScriptRoot/stage_v10.ps1"
. "$PSScriptRoot/../v9_verify/stage_feedback.ps1"
. "$PSScriptRoot/../v9_verify/stage_grid.ps1"
. "$PSScriptRoot/../v9_verify/stage_vertical.ps1"
$me=Get-Process -Id $PID
$me.PriorityClass='BelowNormal'
$me.ProcessorAffinity=0x1d00
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$stamp=Get-Date -Format yyyyMMdd_HHmmss_fff
$run="$root/.sim_out/pds_v10/$stamp"
$stage="$root/.sim_out/v9/v10_$stamp/src"
$src="$run/src"
New-Item -ItemType Directory -Path $run,$stage | Out-Null
foreach($dir in 'fpga_core','fpga_sys','pds_championship','pds_board_vga64/rtl','pds_board_vga64/live_uart_dual/rtl','pds_board_vga64') {
    New-Item -ItemType Directory -Force -Path "$stage/$dir" | Out-Null
    Get-ChildItem "$root/hardware/$dir" -File | Where-Object Extension -in '.v','.vh','.fdc' | Copy-Item -Destination "$stage/$dir"
}
Copy-Item "$PSScriptRoot/../v7_verify/production_config_v7.json" $stage
$cfg=Get-Content -Raw "$stage/production_config_v7.json" | ConvertFrom-Json
$cfg.psobject.Properties | ForEach-Object {"set cfg($($_.Name)) $($_.Value)"} | Set-Content "$stage/production_config.tcl" -Encoding ascii
(Get-Content "$root/hardware/pds_championship/build_v7.tcl" -Raw).Replace('D:/FPGA/hardware/','D:/FPGA/').Replace('D:/FPGA/',$stage.Replace('\','/')+'/').Replace('-fanout_guide 32',"-fanout_guide $Fanout") | Set-Content "$stage/build_v7.tcl"  -Encoding ascii
if($Design -notin 'winner','split'){Set-V9FeedbackSnapshot $stage (@{quartet=1;thermo=2;octet=3}[$Design])}
Set-V9CurveSnapshot $stage
if($Vertical){Set-V9VerticalSnapshot $stage}
Set-V9IdentityGridSnapshot $stage
Copy-Item -Recurse -LiteralPath $stage -Destination $src
if($Design -in 'winner','split'){Set-V10Feedback $src $Design}
if($RemapStore){Set-V10RemapStore $src}
if($LocalBanks){Set-V10ZnccBanks $src}
if($HintsV10){
    . "$PSScriptRoot/stage_tiles.ps1"
    Set-V10Hints $src
}
(Get-Content "$stage/build_v7.tcl" -Raw).Replace($stage.Replace('\','/'),$src.Replace('\','/')) | Set-Content "$src/build_v7.tcl" -Encoding ascii -NoNewline
Get-ChildItem $src -Recurse -File | Get-FileHash | Export-Csv "$run/sources.csv"
$env:V7_OUT_ROOT=$run.Replace('\','/')
$env:V7_SYN_ONLY=0
$env:V7_TAG=''
$env:V7_MODE='720p96_ii1_v7'
$env:V7_CLOCK_NS=($PeriodPs/1000.0).ToString('F3',[System.Globalization.CultureInfo]::InvariantCulture)
Set-Location $run
$options=@{run=$stamp;design=$Design;grid=$true;curve=$true;vertical=$Vertical.IsPresent;remap_store=$RemapStore.IsPresent;local_banks=$LocalBanks.IsPresent;fanout=$Fanout;period_ps=$PeriodPs;seeds=$Seeds}
if($HintsV10){$options.hints=$true}
$options | ConvertTo-Json | Set-Content "$run/strategy.json"
Write-Output $run
if($StageOnly){exit 0}
if($WaitPid -and (Get-Process -Id $WaitPid -ErrorAction SilentlyContinue)){
    "$(Get-Date -Format o) QUEUED until PID $WaitPid" | Tee-Object "$run/status.log" -Append
    Wait-Process -Id $WaitPid -ErrorAction SilentlyContinue
}
$failed=0
foreach($seed in $Seeds) {
    if(Get-Process -Name pds_shell -ErrorAction SilentlyContinue){throw 'PDS already running'}
    if((Get-PSDrive D).Free -lt 10GB){throw 'Insufficient workspace'}
    if((Get-CimInstance Win32_OperatingSystem).FreeVirtualMemory -lt 4MB) {
        # FreeVirtualMemory is reported in KiB. Queue locally when there is
        # less than 4 GiB of commit headroom after the preceding run exits.
        "$(Get-Date -Format o) WAIT memory" | Tee-Object "$run/status.log" -Append
        while((Get-CimInstance Win32_OperatingSystem).FreeVirtualMemory -lt 4MB) {
            Start-Sleep -Seconds 60
        }
        if(Get-Process -Name pds_shell -ErrorAction SilentlyContinue){throw 'PDS already running'}
    }
    $env:V7_SEED=$seed
    $log="$run/ii1-$seed.log"
    "$(Get-Date -Format o) START $Design $seed" | Tee-Object "$run/status.log" -Append
    & 'D:\PDS_2025.2\PDS_2025.2-ads\bin\pds_shell.exe' -file "$src/build_v7.tcl" *> $log
    $rc=$LASTEXITCODE
    if($rc -ne 0 -or !(Select-String -Quiet 'PDS v7 BUILD DONE' $log)){$failed++; "FAILED $seed $rc $log" | Tee-Object "$run/status.log" -Append; continue}
    $tag=$env:V7_CLOCK_NS.Replace('.','p')
    $rtr="$run/$($env:V7_MODE)_s$($seed)_$($tag)ns/prj_tasks/pnr_1/report_timing/v6_top_inst.rtr"
    if (!(Test-Path $rtr)){$failed++; "MISSING $rtr" | Tee-Object "$run/status.log" -Append; continue}
    $summary=(Select-String 'Design Summary' $rtr | Select-Object -First 1).Line
    if($summary -notmatch 'All Constraints Met' -or (Select-String -Quiet 'Adm-4096' $log)){$failed++}
    "$(Get-Date -Format o) DONE $seed $summary" | Tee-Object "$run/status.log" -Append
}
exit $failed
