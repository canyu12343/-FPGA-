param(
    [int]$Frames = 2
)

$ErrorActionPreference = "Continue"
$veril = "D:\cerc01\oss-cad-suite\bin\verilator_bin.exe"
$vinc  = "D:\cerc01\oss-cad-suite\share\verilator\include"
$gpp   = "D:\computer\mingw64\bin\g++.exe"
$env:PATH = "D:\computer\mingw64\bin;D:\cerc01\oss-cad-suite\bin;" + $env:PATH
$env:VERILATOR_ROOT = "D:\cerc01\oss-cad-suite\share\verilator"

$resDir = "D:\FPGA\verification\board_test_kit\results\A3_verilator_720p"
New-Item -ItemType Directory -Force -Path $resDir | Out-Null

$rtlFiles = @(
    "hardware/fpga_core/grid_lut_interp.v", "hardware/fpga_core/remap_bilinear.v", "hardware/fpga_core/ad_census7_omni.v",
    "hardware/fpga_core/fwd_line_swap_v5.v", "hardware/fpga_core/sgm_feedback_v5.v", "hardware/fpga_core/sgm_feedback_v6.v",
    "hardware/fpga_core/sgm_5path_wta_fused.v", "hardware/fpga_core/log2_q16_v5.v", "hardware/fpga_core/zncc11_refine_v6.v",
    "hardware/fpga_core/plane_gate_v5.v", "hardware/fpga_core/hole_fill_guided.v", "hardware/fpga_core/ccl_3d_locator.v",
    "hardware/fpga_sys/stereo_sync_align.v", "hardware/fpga_sys/obstacle_5sector.v", "hardware/fpga_sys/crc16_ccitt.v",
    "hardware/fpga_sys/udp_ipg_pacer.v", "hardware/fpga_sys/udp_packet_framer.v", "hardware/fpga_sys/turbo_cmap_lut.v",
    "hardware/fpga_sys/hdmi_hud_quad.v", "hardware/fpga_sys/rect_join_v6.v", "hardware/fpga_sys/remap_scheduler_v6.v",
    "hardware/fpga_sys/stereo_vision_top.v"
)

$modes = @(
    @{ Name="720p96_II1"; II2=0 },
    @{ Name="720p96_II2"; II2=1 }
)

$fail = 0
Push-Location D:\FPGA
foreach ($m in $modes) {
    $objDir = "D:\FPGA\.sim_out\v61\veril_$($m.Name)"
    New-Item -ItemType Directory -Force -Path $objDir | Out-Null
    Write-Host "`n[A3-Verilator] 正在编译 $($m.Name) (1280x720 D96 Q6 非旁路全链路, FB_MODE_II2=$($m.II2))..." -ForegroundColor Cyan

    & $veril --cc --Mdir $objDir --top-module stereo_vision_top `
        -Wno-WIDTH -Wno-CASEINCOMPLETE -Wno-UNSIGNED -Wno-CMPCONST -Wno-UNUSED -Wno-UNOPTFLAT -Wno-DECLFILENAME -Wno-BLKSEQ -Wno-LATCH `
        "-GIMG_W=1280" "-GIMG_H=720" "-GDMAX=96" "-GFRAC=6" "-GUSE_REMAP_SCHED=1" "-GUSE_V6_FB=1" "-GUSE_ZNCC=1" "-GUSE_PLANE_GATE=1" `
        "-GSTRICT_C63=1" "-GSTRICT_MASK=1" "-GENABLE_V5_CTRL=1" "-GFB_MODE_II2=$($m.II2)" `
        $rtlFiles *>&1 | Tee-Object -FilePath "$resDir\$($m.Name)_verilate.log"
    if ($LASTEXITCODE -ne 0) { Write-Host "[FAIL] Verilate $($m.Name)" -ForegroundColor Red; $fail++; continue }

    $cppFiles = Get-ChildItem -Path $objDir -Filter "*.cpp" | ForEach-Object { $_.FullName }
    $exePath  = Join-Path $objDir "sim_$($m.Name).exe"
    Write-Host "[A3-Verilator] g++ 编译仿真可执行文件 (约 1-2 分钟)..." -ForegroundColor Cyan
    & $gpp -O2 -std=c++17 -I"$objDir" -I"$vinc" -I"$vinc\vltstd" `
        "D:\FPGA\verification\v61_verify\sim_720p_verilator.cpp" "$vinc\verilated.cpp" "$vinc\verilated_threads.cpp" $cppFiles `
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
Pop-Location
Write-Host "`n结果已保存至: $resDir" -ForegroundColor Green
exit $fail
