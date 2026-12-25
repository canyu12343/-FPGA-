param(
    [switch]$SkipProdChain,
    [switch]$SkipLegacy1000
)

$ErrorActionPreference = "Continue"
$env:PATH = "D:\cerc01\oss-cad-suite\bin;D:\cerc01\oss-cad-suite\lib;" + $env:PATH
$resDir = "D:\FPGA\verification\board_test_kit\results\A1_rtl_regression"
New-Item -ItemType Directory -Force -Path $resDir | Out-Null
$summaryLog = Join-Path $resDir "A1_summary.log"
"=== A1 RTL FULL REGRESSION START: $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss') ===" | Tee-Object -FilePath $summaryLog

$fail = 0
if (-not $SkipProdChain) {
    Write-Host "`n[A1-1/2] 编译并运行 tb_prod_chain_v61.sv (D32 非旁路全工况 + 真实 D96 II=2 & II=1 逐点对拍)..." -ForegroundColor Cyan
    $outDir = "D:\FPGA\.sim_out\v61\prod_chain"
    New-Item -ItemType Directory -Force -Path $outDir | Out-Null
    $env:TEMP = $env:TMP = $env:TMPDIR = $outDir
    Push-Location D:\FPGA
    iverilog -g2012 -s tb_prod_chain_v61 -o "$outDir\tb_prod_chain_v61.vvp" `
        hardware/fpga_core/grid_lut_interp.v hardware/fpga_core/remap_bilinear.v hardware/fpga_core/ad_census7_omni.v `
        hardware/fpga_core/fwd_line_swap_v5.v hardware/fpga_core/sgm_feedback_v5.v hardware/fpga_core/sgm_feedback_v6.v `
        hardware/fpga_core/sgm_5path_wta_fused.v hardware/fpga_core/log2_q16_v5.v hardware/fpga_core/zncc11_refine_v6.v `
        hardware/fpga_core/plane_gate_v5.v hardware/fpga_core/hole_fill_guided.v hardware/fpga_core/ccl_3d_locator.v `
        hardware/fpga_sys/stereo_sync_align.v hardware/fpga_sys/obstacle_5sector.v hardware/fpga_sys/crc16_ccitt.v `
        hardware/fpga_sys/udp_ipg_pacer.v hardware/fpga_sys/udp_packet_framer.v hardware/fpga_sys/turbo_cmap_lut.v `
        hardware/fpga_sys/hdmi_hud_quad.v hardware/fpga_sys/rect_join_v6.v hardware/fpga_sys/remap_scheduler_v6.v `
        hardware/fpga_sys/stereo_vision_top.v hardware/fpga_sys/tb_prod_chain_v61.sv
    $rc1 = $LASTEXITCODE
    if ($rc1 -eq 0) {
        vvp "$outDir\tb_prod_chain_v61.vvp" *>&1 | Tee-Object -FilePath "$resDir\tb_prod_chain_v61.log"
        $rc1 = $LASTEXITCODE
        if (-not (Select-String -Path "$resDir\tb_prod_chain_v61.log" -Pattern "ALL_PASS" -Quiet)) {
            $rc1 = 2
        }
    }
    Pop-Location
    "tb_prod_chain_v61 rc=$rc1" | Tee-Object -FilePath $summaryLog -Append
    if ($rc1 -ne 0) { $fail++ }
}

if (-not $SkipLegacy1000) {
    Write-Host "`n[A1-2/2] 运行全量历史回归 (含 1000 帧 tb_contract_v5 + v5_audit + v6_short + 01_code 615 文件 SHA-256)..." -ForegroundColor Cyan
    powershell -NoProfile -ExecutionPolicy Bypass -File "D:\FPGA\verification\v61_verify\run_legacy_wrapped.ps1" *>&1 | Tee-Object -FilePath "$resDir\legacy_1000f_regression.log"
    $rc2 = $LASTEXITCODE
    if (Test-Path "D:\FPGA\.sim_out\v61\legacy_reg\summary.txt") {
        Copy-Item -Force "D:\FPGA\.sim_out\v61\legacy_reg\summary.txt" "$resDir\legacy_summary.txt"
    }
    "legacy_1000f_regression rc=$rc2" | Tee-Object -FilePath $summaryLog -Append
    if ($rc2 -ne 0) { $fail++ }
}

"=== A1 DONE: $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss') fail=$fail ===" | Tee-Object -FilePath $summaryLog -Append
Write-Host "`n结果已保存至: $resDir" -ForegroundColor Green
exit $fail
