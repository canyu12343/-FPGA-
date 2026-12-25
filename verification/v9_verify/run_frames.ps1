param([switch]$Vertical,[switch]$LocalCurve,[switch]$GridGuard,[int]$WaitPid=0,[ValidateRange(0,3)][int]$Cache=1,
    [ValidateRange(1,10000)][int]$Frames = 3, [switch]$ProductionOnly, [ValidateSet(0,1,2)][int]$II = 0,
    [switch]$StageOnly
)

$ErrorActionPreference = "Stop"
. "$PSScriptRoot/stage_feedback.ps1"
. "$PSScriptRoot/stage_grid.ps1"
. "$PSScriptRoot/stage_vertical.ps1"
Set-Location "$PSScriptRoot/../.."
$veril = "D:\cerc01\oss-cad-suite\bin\verilator_bin.exe"
$vinc  = "D:\cerc01\oss-cad-suite\share\verilator\include"
$gpp   = "D:\computer\mingw64\bin\g++.exe"
$env:PATH = "D:\computer\mingw64\bin;D:\cerc01\oss-cad-suite\bin;" + $env:PATH
$env:VERILATOR_ROOT = "D:\cerc01\oss-cad-suite\share\verilator"

$resDir = "D:\FPGA\verification\board_test_kit\results_v9\A3_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -ItemType Directory -Force -Path $resDir | Out-Null

$rtlFiles = @(
    "fpga_core/grid_lut_interp.v", "fpga_core/remap_bilinear.v", "fpga_core/ad_census7_omni.v",
    "fpga_core/fwd_line_swap_v5.v", "fpga_core/sgm_feedback_v5.v", "fpga_core/sgm_feedback_v6.v",
    "fpga_core/sgm_5path_wta_fused.v", "fpga_core/log2_q16_v5.v", "fpga_core/zncc11_refine_v6.v",
    "fpga_core/plane_gate_v5.v", "fpga_core/hole_fill_guided.v", "fpga_core/ccl_3d_locator.v",
    "fpga_sys/stereo_sync_align.v", "fpga_sys/obstacle_5sector.v", "fpga_sys/crc16_ccitt.v",
    "fpga_sys/udp_ipg_pacer.v", "fpga_sys/udp_packet_framer.v", "fpga_sys/turbo_cmap_lut.v",
    "fpga_sys/hdmi_hud_quad.v", "fpga_sys/rect_join_v6.v", "fpga_sys/remap_scheduler_v6.v",
    "fpga_sys/stereo_vision_top.v"
)

$cfg=Get-Content -Raw verification/v7_verify/production_config_v7.json | ConvertFrom-Json
$modes = @(foreach($swap in 1,0){
    if($ProductionOnly -and !$swap){continue}
    foreach($i in 1,2){
        if($II -and $II -ne $i){continue}
        @{Name="swap$($swap)_II$i"; II2=$i-1; Swap=$swap}
    }
})
$srcDir="D:/FPGA/.sim_out/v9/$(Split-Path -Leaf $resDir)/src"
$aux=if($Cache -eq 3){'fpga_core/sgm_min_octet_v9.v'}elseif($Cache -eq 2){'fpga_core/sgm_min_thermo_v9.v'}else{'fpga_core/sgm_min_cache_v9.v'}
if($GridGuard){$rtlFiles+="fpga_sys/grid_commit_v9.v"}
$inputs=($rtlFiles + @($aux,'docs/v7_verify/sim_720p_verilator_v7.cpp','docs/v7_verify/production_config_v7.json'))
if($LocalCurve){$inputs+="fpga_core/sgm_local_curve_v9.v"}
if($Vertical){$inputs+="fpga_core/sgm_vertical_v9.v"}
foreach($f in $inputs){
    New-Item -Type Directory -Force -Path (Split-Path "$srcDir/$f") | Out-Null
    $inputPath=if($f.StartsWith('docs/')){'verification/'+$f.Substring(5)}else{'hardware/'+$f}
    Copy-Item -LiteralPath $inputPath -Destination "$srcDir/$f"
}
Set-V9FeedbackSnapshot $srcDir $Cache
if($LocalCurve){Set-V9CurveSnapshot $srcDir}
if($Vertical){Set-V9VerticalSnapshot $srcDir}
if($GridGuard){Set-V9IdentityGridSnapshot $srcDir}
Get-ChildItem $srcDir -Recurse -File | Get-FileHash | Export-Csv "$resDir/hashes.csv"
$cfg=Get-Content -Raw "$srcDir/docs/v7_verify/production_config_v7.json" | ConvertFrom-Json
if($StageOnly){
    if(!$GridGuard -or $II -ne 1 -or !$ProductionOnly -or $Frames -ne 30){throw "Expected 30 production frames and verified grid"}
    $inputs | Set-Content "$resDir/inputs.txt" -Encoding ascii
    $rtlFiles | Set-Content "$resDir/compiled.txt" -Encoding ascii
    "$resDir"
    return
}
$fail = 0
if($WaitPid -and (Get-Process -Id $WaitPid -ErrorAction SilentlyContinue)){
    Write-Host "Waiting for process $WaitPid before compiling $resDir"
    Wait-Process -Id $WaitPid -ErrorAction SilentlyContinue
}
Push-Location $srcDir
foreach ($m in $modes) {
    $objDir = "D:\FPGA\.sim_out\v9\$(Split-Path -Leaf $resDir)\veril_$($m.Name)"
    New-Item -ItemType Directory -Force -Path $objDir | Out-Null
    Write-Host "`n[A3-Verilator] 正在编译 $($m.Name) (1280x720 D96 Q6 非旁路全链路, FB_MODE_II2=$($m.II2))..." -ForegroundColor Cyan

    $cfg.USE_SWAP_BUF=$m.Swap
    $params=@($cfg.psobject.Properties | ForEach-Object {"-G$($_.Name)=$($_.Value)"}) + "-GFB_MODE_II2=$($m.II2)"
    $params | Set-Content "$resDir/$($m.Name)_params.txt"
    & $veril -DV7_CHECK --cc --Mdir $objDir --top-module stereo_vision_top `
        -Wno-WIDTH -Wno-CASEINCOMPLETE -Wno-UNSIGNED -Wno-CMPCONST -Wno-UNUSED -Wno-UNOPTFLAT -Wno-DECLFILENAME -Wno-BLKSEQ -Wno-LATCH `
        @params $rtlFiles *>&1 | Tee-Object -FilePath "$resDir\$($m.Name)_verilate.log"
    if ($LASTEXITCODE -ne 0) { Write-Host "[FAIL] Verilate $($m.Name)" -ForegroundColor Red; $fail++; continue }

    $cppFiles = Get-ChildItem -Path $objDir -Filter "*.cpp" | ForEach-Object { $_.FullName }
    $exePath  = Join-Path $objDir "sim_$($m.Name).exe"
    Write-Host "[A3-Verilator] g++ 编译仿真可执行文件 (约 1-2 分钟)..." -ForegroundColor Cyan
    & $gpp -Wno-attributes -O2 -std=c++17 -I"$objDir" -I"$vinc" -I"$vinc\vltstd" `
        "$srcDir/docs/v7_verify/sim_720p_verilator_v7.cpp" "$vinc\verilated.cpp" "$vinc\verilated_threads.cpp" $cppFiles `
        -lpsapi -o $exePath *>&1 | Tee-Object -FilePath "$resDir\$($m.Name)_gpp.log"
    if ($LASTEXITCODE -ne 0) { Write-Host "[FAIL] g++ $($m.Name)" -ForegroundColor Red; $fail++; continue }

    Write-Host "[A3-Verilator] 运行真实 1280x720 连续 $Frames 帧全像素仿真..." -ForegroundColor Cyan
    $t0 = Get-Date
    & $exePath $Frames *>&1 | Tee-Object -FilePath "$resDir\$($m.Name)_run.log"
    $rc = $LASTEXITCODE
    $dt = [math]::Round(((Get-Date) - $t0).TotalSeconds, 1)
    Write-Host "[A3-Verilator] $($m.Name) DONE: rc=$rc (${dt}s)" -ForegroundColor Green
    if ($rc -ne 0) { $fail++ }
}
if(!$fail -and $modes.Count -gt 1) {
    $ref=$null
    foreach($m in $modes){
        $crc=(Select-String 'crc32=([a-f0-9]{8})' "$resDir/$($m.Name)_run.log" | ForEach-Object {$_.Matches[0].Groups[1].Value}) -join ','
        if(!$crc -or ($ref -and $crc -ne $ref)){$fail++; Write-Host "CRC mismatch $($m.Name)"}
        $ref=$crc
    }
}
"failed=$fail" | Set-Content "$resDir/status.txt"
Pop-Location
Write-Host "`n结果已保存至: $resDir" -ForegroundColor Green
exit $fail

