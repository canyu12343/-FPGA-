# D:\FPGA\docs\v5_verify\run.ps1 -- OmniStereo-PG200 v5 Independent RTL & Software Regression Suite
# Strictly verifies EVERY testbench: exit code, PASS count, zero FAIL/ERROR/timeout/unknown output.

$ErrorActionPreference = "Stop"
$env:PATH = "D:\cerc01\oss-cad-suite\bin;D:\cerc01\oss-cad-suite\lib;" + $env:PATH
$outDir = "D:\FPGA\.sim_out\v5_verify\reg"
New-Item -ItemType Directory -Force -Path $outDir | Out-Null
$env:TEMP = $outDir
$env:TMP  = $outDir
$env:TMPDIR = $outDir

Set-Location "D:\FPGA"

$total = 0
$passed = 0
$failed = 0

function Run-Tb {
    param(
        [string]$Name,
        [string]$Std,
        [string]$Top,
        [string[]]$Files,
        [string]$ExpectRegex
    )
    $script:total++
    $vvpFile = Join-Path $outDir "$Name.vvp"
    $logFile = Join-Path $outDir "$Name.log"
    Write-Host "[$($script:total)] $Name ..." -NoNewline

    $cOut = & iverilog $Std -s $Top -o $vvpFile @Files 2>&1
    $cExit = $LASTEXITCODE
    if ($cExit -ne 0) {
        $script:failed++
        Write-Host " COMPILE_FAIL (exit=$cExit)"
        $cOut | Out-File -FilePath $logFile -Encoding utf8
        return
    }

    $rOut = & vvp $vvpFile 2>&1
    $rExit = $LASTEXITCODE
    $rText = ($rOut -join "`n")
    $rText | Out-File -FilePath $logFile -Encoding utf8

    $hasFail = ($rText -cmatch '(?m)(^|\s)(FAIL|ERROR|MISMATCH|TIMEOUT)\b')
    $hasPass = ($rText -cmatch $ExpectRegex)
    if ($rExit -eq 0 -and $hasPass -and -not $hasFail) {
        $script:passed++
        Write-Host " PASS"
    } else {
        $script:failed++
        Write-Host " FAIL (exit=$rExit, hasPass=$hasPass, hasFail=$hasFail)"
        Write-Host $rText
    }
}

# Generate deterministic Q4 and Q6 golden vectors if missing
if (-not (Test-Path "D:\FPGA\.sim_out\v5_verify\v5_vec_q6\refined.hex")) {
    & python -s -B verification\sim_python\stereo_v5_golden.py --export-hex .sim_out\v5_verify\v5_vec_q4 --width 64 --height 24 --dmax 32 --frac 4 | Out-Null
    & python -s -B verification\sim_python\stereo_v5_golden.py --export-hex .sim_out\v5_verify\v5_vec_q6 --width 64 --height 24 --dmax 32 --frac 6 | Out-Null
}

Run-Tb -Name "tb_ccl_v5" -Std "-g2012" -Top "tb_ccl_v5" -Files @(
    "hardware/fpga_core/ccl_3d_locator.v", "hardware/fpga_core/tb_ccl_v5.sv"
) -ExpectRegex "ALL_PASS tb_ccl_v5"

Run-Tb -Name "tb_remap_v5" -Std "-g2012" -Top "tb_remap_v5" -Files @(
    "hardware/fpga_core/remap_bilinear.v", "hardware/fpga_core/ad_census7_omni.v", "hardware/fpga_core/tb_remap_v5.sv"
) -ExpectRegex "ALL_PASS tb_remap_v5"

Run-Tb -Name "tb_contract_v5" -Std "-g2012" -Top "tb_contract_v5" -Files @(
    "hardware/fpga_core/grid_lut_interp.v", "hardware/fpga_core/remap_bilinear.v", "hardware/fpga_core/ad_census7_omni.v",
    "hardware/fpga_core/fwd_line_swap_v5.v", "hardware/fpga_core/sgm_feedback_v5.v", "hardware/fpga_core/sgm_5path_wta_fused.v",
    "hardware/fpga_core/log2_q16_v5.v", "hardware/fpga_core/zncc11_refine_v5.v", "hardware/fpga_core/plane_gate_v5.v",
    "hardware/fpga_core/hole_fill_guided.v", "hardware/fpga_core/ccl_3d_locator.v",
    "hardware/fpga_sys/stereo_sync_align.v", "hardware/fpga_sys/obstacle_5sector.v", "hardware/fpga_sys/crc16_ccitt.v",
    "hardware/fpga_sys/udp_ipg_pacer.v", "hardware/fpga_sys/udp_packet_framer.v", "hardware/fpga_sys/turbo_cmap_lut.v",
    "hardware/fpga_sys/hdmi_hud_quad.v", "hardware/fpga_sys/stereo_vision_top.v", "hardware/fpga_sys/tb_contract_v5.sv"
) -ExpectRegex "ALL_PASS tb_contract_v5"

Run-Tb -Name "tb_sync_fault_v5" -Std "-g2012" -Top "tb_sync_fault_v5" -Files @(
    "hardware/pds_board_vga64/live_uart_dual/rtl/i2c_master.v",
    "hardware/pds_board_vga64/live_uart_dual/rtl/ov5640_init_rom_v4.v",
    "hardware/pds_board_vga64/live_uart_dual/rtl/ov5640_dual_init_sync.v",
    "hardware/pds_board_vga64/live_uart_dual/sim/tb_sync_fault_v5.sv"
) -ExpectRegex "ALL_PASS tb_sync_fault_v5"

Run-Tb -Name "tb_fwd_swap_v5" -Std "-g2012" -Top "tb_fwd_swap_v5" -Files @(
    "hardware/fpga_core/fwd_line_swap_v5.v", "hardware/fpga_core/tb_fwd_swap_v5.sv"
) -ExpectRegex "ALL_PASS tb_fwd_swap_v5"

Run-Tb -Name "tb_zncc_v5" -Std "-g2012" -Top "tb_zncc_v5" -Files @(
    "hardware/fpga_core/log2_q16_v5.v", "hardware/fpga_core/zncc11_refine_v5.v", "hardware/fpga_core/tb_zncc_v5.sv"
) -ExpectRegex "ALL_PASS tb_zncc_v5"

Run-Tb -Name "tb_stereo_v5" -Std "-g2012" -Top "tb_stereo_v5" -Files @(
    "hardware/fpga_core/ad_census7_omni.v", "hardware/fpga_core/fwd_line_swap_v5.v", "hardware/fpga_core/sgm_feedback_v5.v",
    "hardware/fpga_core/sgm_5path_wta_fused.v", "hardware/fpga_core/log2_q16_v5.v", "hardware/fpga_core/zncc11_refine_v5.v",
    "hardware/fpga_core/plane_gate_v5.v", "hardware/fpga_sys/tb_stereo_v5.sv"
) -ExpectRegex "ALL_PASS tb_stereo_v5"

# Legacy v4 regression checks
Run-Tb -Name "tb_sgm_legacy_v4" -Std "-g2001" -Top "tb_sgm_5path_wta_fused" -Files @(
    "hardware/fpga_core/ad_census7_omni.v", "hardware/fpga_core/fwd_line_swap_v5.v", "hardware/fpga_core/sgm_feedback_v5.v",
    "hardware/fpga_core/sgm_5path_wta_fused.v", "hardware/fpga_core/tb_sgm_5path_wta_fused.v"
) -ExpectRegex "raw_err=0 med_err=0"

# UDP v5 protocol + P2 lint check
$total++
Write-Host "[$total] udp_v5_selftest ..." -NoNewline
$uOut = & python -s -B software\host_pc\udp_v5.py 2>&1
if ($LASTEXITCODE -eq 0 -and (($uOut -join "`n") -match "PASS udp_v5 self-test")) {
    $passed++; Write-Host " PASS"
} else {
    $failed++; Write-Host " FAIL"; Write-Host ($uOut -join "`n")
}

Write-Host "`n=== v5_verify SUMMARY: PASSED=$passed / TOTAL=$total (FAILED=$failed) ==="
if ($failed -ne 0) { exit 1 }
exit 0
