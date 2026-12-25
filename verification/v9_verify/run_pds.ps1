param([switch]$Vertical,[switch]$LocalCurve,[switch]$GridGuard,[ValidateRange(7000,20000)][int]$PeriodPs=10000,[ValidateRange(0,3)][int]$Cache=1,[string[]]$Modes=@('ii1'),[int[]]$Seeds=@(2,1,3),[switch]$SynOnly,[int]$WaitPid=0,[switch]$WithUart,[ValidateRange(8,128)][int]$FanoutGuide=32)
$ErrorActionPreference='Stop'
. "$PSScriptRoot/stage_feedback.ps1"
. "$PSScriptRoot/stage_grid.ps1"
. "$PSScriptRoot/stage_vertical.ps1"
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$run="$root/.sim_out/pds_v9/$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
$src="$run/src"
New-Item -ItemType Directory -Path $src | Out-Null
foreach($dir in 'fpga_core','fpga_sys','pds_championship','pds_board_vga64/rtl','pds_board_vga64/live_uart_dual/rtl','pds_board_vga64') {
    New-Item -Type Directory -Force -Path "$src/$dir" | Out-Null
    Get-ChildItem "$root/hardware/$dir" -File | Where-Object Extension -in '.v','.vh','.fdc' | Copy-Item -Destination "$src/$dir"
}
if ($WithUart) {
    New-Item -Type Directory -Path "$src/pds_board_vga64/live_uart_dual/pds" | Out-Null
    Copy-Item "$root/hardware/pds_board_vga64/live_uart_dual/pds/live_uart_dual.fdc" "$src/pds_board_vga64/live_uart_dual/pds/"
    (Get-Content "$root/verification/board_test_kit/05_offline_heavy_runs/build_dual_uart_v7.tcl" -Raw).Replace('D:/FPGA/hardware/','D:/FPGA/').Replace('D:/FPGA/',$src.Replace('\','/')+'/') | Set-Content "$src/uart.tcl" -Encoding ascii
}
Copy-Item "$PSScriptRoot/../v7_verify/production_config_v7.json" $src
$cfg=Get-Content -Raw "$src/production_config_v7.json" | ConvertFrom-Json
$cfg.psobject.Properties | ForEach-Object {"set cfg($($_.Name)) $($_.Value)"} | Set-Content "$src/production_config.tcl" -Encoding ascii
(Get-Content "$root/hardware/pds_championship/build_v7.tcl" -Raw).Replace('D:/FPGA/hardware/','D:/FPGA/').Replace('D:/FPGA/',$src.Replace('\','/')+'/').Replace('-fanout_guide 32',"-fanout_guide $FanoutGuide") | Set-Content "$src/build_v7.tcl"  -Encoding ascii
Set-V9FeedbackSnapshot $src $Cache
if($LocalCurve){Set-V9CurveSnapshot $src}
if($Vertical){Set-V9VerticalSnapshot $src}
if($GridGuard){Set-V9IdentityGridSnapshot $src}
Get-ChildItem $src -Recurse -File | Get-FileHash | Export-Csv "$run/sources.csv"
$env:V7_OUT_ROOT=$run.Replace('\','/')
$env:V7_SYN_ONLY=[int]$SynOnly.IsPresent
$env:V7_TAG=''
Set-Location $run
"fanout_guide=$FanoutGuide cache=$Cache grid_guard=$($GridGuard.IsPresent) local_curve=$($LocalCurve.IsPresent) vertical=$($Vertical.IsPresent) ii1_period_ps=$PeriodPs" | Set-Content "$run/strategy.txt"
$failed=0
if($WaitPid -and (Get-Process -Id $WaitPid -ErrorAction SilentlyContinue)){
    "$(Get-Date -Format o) QUEUED until PID $WaitPid" | Tee-Object "$run/status.log" -Append
    Wait-Process -Id $WaitPid -ErrorAction SilentlyContinue
}
if($WithUart){
    $env:V7_UART_DIR=$env:V7_OUT_ROOT+'/uart'
    "$(Get-Date -Format o) START uart" | Tee-Object "$run/status.log" -Append
    & 'D:\PDS_2025.2\PDS_2025.2-ads\bin\pds_shell.exe' -file "$src/uart.tcl" *> "$run/uart.log"
    $code=$LASTEXITCODE
    $timing="$run/uart/prj_tasks/pnr_1/report_timing/dual_uart_v7.rtr"
    $ok=($code -eq 0 -and (Test-Path $timing) -and (Select-String -Quiet 'Design Summary .*All Constraints Met' $timing) -and (Get-ChildItem "$run/uart" -Recurse -Filter *.sbit))
    if(!$ok){$failed++}
    "$(Get-Date -Format o) DONE uart pass=$ok rc=$code" | Tee-Object "$run/status.log" -Append
}
foreach($seed in $Seeds) {
    foreach($mode in $Modes) {
        if($mode -notin 'ii1','ii2','board'){throw 'Unknown mode'}
        $env:V7_MODE="720p96_$($mode)_v7"
        $env:V7_SEED=$seed
        $env:V7_CLOCK_NS=if($mode -eq 'ii2'){'9.500'}elseif($mode -eq 'ii1'){($PeriodPs/1000.0).ToString('F3',[System.Globalization.CultureInfo]::InvariantCulture)}else{'10.000'}
        $log="$run/$mode-$seed.log"
        "$(Get-Date -Format o) START $mode $seed" | Tee-Object "$run/status.log" -Append
        & 'D:\PDS_2025.2\PDS_2025.2-ads\bin\pds_shell.exe' -file "$src/build_v7.tcl" *> $log
        $rc=$LASTEXITCODE
        if($rc -ne 0 -or !(Select-String -Quiet 'PDS v7 BUILD DONE' $log)){$failed++; "FAILED $mode $seed $rc $log" | Tee-Object "$run/status.log" -Append; continue}
        $tag=$env:V7_CLOCK_NS.Replace('.','p')
        $pnr="$run/$($env:V7_MODE)_s$($seed)_$($tag)ns/prj_tasks/pnr_1"
        if(!$SynOnly){
            $rtr="$pnr/report_timing/v6_top_inst.rtr"
            if (!(Test-Path $rtr)){$failed++; "MISSING $rtr" | Tee-Object "$run/status.log" -Append; continue}
            $summary=(Select-String 'Design Summary' $rtr | Select-Object -First 1).Line
            if($summary -notmatch 'All Constraints Met' -or (Select-String -Quiet 'Adm-4096' $log)){$failed++}
            "$(Get-Date -Format o) DONE $mode $seed $summary" | Tee-Object "$run/status.log" -Append
        }
    }
}

exit $failed
