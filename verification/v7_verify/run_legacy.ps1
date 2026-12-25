param([string]$Only='.*')
# D:\FPGA\docs\v7_verify\run_legacy.ps1
# Independent v6.1 regression wrapper covering:
#   - All v5_verify testbenches (incl. 1000-frame tb_contract_v5 linked with v6 RTL)
#   - All v5_audit testbenches (tb_review, tb_sgm_5path_wta_fused, tb_frame_admit_v4, tb_stereo_vision_top, tb_ov5640_dual_init_sync)
#   - All v6_verify short tests (redirected to .sim_out/v7/legacy_reg so .sim_out/v6 is untouched!)
#   - Full 615-file 01_code baseline SHA-256 verification
# Writes ONLY to D:\FPGA\.sim_out\v7\legacy_reg (NEVER overwrites v5/v6 historical evidence!).

$ErrorActionPreference = "Stop"
Set-Location "D:\FPGA"

$env:PATH = "D:\cerc01\oss-cad-suite\bin;D:\cerc01\oss-cad-suite\lib;" + $env:PATH
$outDir = "D:\FPGA\.sim_out\v7\legacy_reg"
$outDir += "_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -ItemType Directory -Force -Path $outDir | Out-Null
$env:TEMP = $outDir
$env:TMP  = $outDir
$env:TMPDIR = $outDir

$total = 0
$passed = 0
$failed = 0

$TOP_RTL = @(
    "hardware/fpga_core/grid_lut_interp.v", "hardware/fpga_core/remap_bilinear.v", "hardware/fpga_core/ad_census7_omni.v",
    "hardware/fpga_core/fwd_line_swap_v5.v", "hardware/fpga_core/sgm_feedback_v5.v", "hardware/fpga_core/sgm_feedback_v6.v",
    "hardware/fpga_core/sgm_5path_wta_fused.v", "hardware/fpga_core/log2_q16_v5.v", "hardware/fpga_core/zncc11_refine_v6.v",
    "hardware/fpga_core/plane_gate_v5.v", "hardware/fpga_core/hole_fill_guided.v", "hardware/fpga_core/ccl_3d_locator.v",
    "hardware/fpga_sys/stereo_sync_align.v", "hardware/fpga_sys/obstacle_5sector.v", "hardware/fpga_sys/crc16_ccitt.v",
    "hardware/fpga_sys/udp_ipg_pacer.v", "hardware/fpga_sys/udp_packet_framer.v", "hardware/fpga_sys/turbo_cmap_lut.v",
    "hardware/fpga_sys/hdmi_hud_quad.v", "hardware/fpga_sys/rect_join_v6.v", "hardware/fpga_sys/remap_scheduler_v6.v",
    "hardware/fpga_sys/stereo_vision_top.v"
)

function Run-Tb {
    param([string]$Name, [string]$Std, [string]$Top, [string[]]$Files, [string]$ExpectRegex)
    if ($Name -notmatch $Only) {return}
    $script:total++
    $vvpFile = Join-Path $outDir "$Name.vvp"
    $logFile = Join-Path $outDir "$Name.log"
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    Write-Host "[$($script:total)] $Name ..." -NoNewline
    $cOut = & iverilog $Std -s $Top -o $vvpFile @Files 2>&1
    $cExit = $LASTEXITCODE
    if ($cExit -ne 0) {
        $sw.Stop(); $script:failed++
        Write-Host (" COMPILE_FAIL (exit=$cExit, {0:N1}s)" -f $sw.Elapsed.TotalSeconds)
        ($cOut -join "`n") | Out-File -FilePath $logFile -Encoding utf8
        return
    }
    $rOut = & vvp $vvpFile 2>&1
    $rExit = $LASTEXITCODE
    $sw.Stop()
    $rText = ($rOut -join "`n")
    $rText | Out-File -FilePath $logFile -Encoding utf8
    $hasFail = ($rText -cmatch '(?m)(^|\s)(FAIL|ERROR|MISMATCH|TIMEOUT)\b')
    $hasPass = ($rText -cmatch $ExpectRegex)
    if ($rExit -eq 0 -and $hasPass -and -not $hasFail) {
        $script:passed++
        Write-Host (" PASS ({0:N1}s)" -f $sw.Elapsed.TotalSeconds)
    } else {
        $script:failed++
        Write-Host (" FAIL (exit=$rExit, pass=$hasPass, fail=$hasFail, {0:N1}s)" -f $sw.Elapsed.TotalSeconds)
    }
}

# --- v5_verify suite (isolated into v61/legacy_reg) ---
Run-Tb "v5_tb_ccl_v5" "-g2012" "tb_ccl_v5" @("hardware/fpga_core/ccl_3d_locator.v", "hardware/fpga_core/tb_ccl_v5.sv") "ALL_PASS tb_ccl_v5"
Run-Tb "v5_tb_remap_v5" "-g2012" "tb_remap_v5" @("hardware/fpga_core/remap_bilinear.v", "hardware/fpga_core/ad_census7_omni.v", "hardware/fpga_core/tb_remap_v5.sv") "ALL_PASS tb_remap_v5"
Run-Tb "v5_tb_contract_1000f" "-g2012" "tb_contract_v5" ($TOP_RTL + @("hardware/fpga_sys/tb_contract_v5.sv")) "ALL_PASS tb_contract_v5"
Run-Tb "v5_tb_sync_fault_v5" "-g2012" "tb_sync_fault_v5" @(
    "hardware/pds_board_vga64/live_uart_dual/rtl/i2c_master.v",
    "hardware/pds_board_vga64/live_uart_dual/rtl/ov5640_init_rom_v4.v",
    "hardware/pds_board_vga64/live_uart_dual/rtl/ov5640_dual_init_sync.v",
    "hardware/pds_board_vga64/live_uart_dual/sim/tb_sync_fault_v5.sv"
) "ALL_PASS tb_sync_fault_v5"
Run-Tb "v5_tb_fwd_swap_v5" "-g2012" "tb_fwd_swap_v5" @("hardware/fpga_core/fwd_line_swap_v5.v", "hardware/fpga_core/tb_fwd_swap_v5.sv") "ALL_PASS tb_fwd_swap_v5"
Run-Tb "v5_tb_zncc_v5" "-g2012" "tb_zncc_v5" @("hardware/fpga_core/log2_q16_v5.v", "hardware/fpga_core/zncc11_refine_v5.v", "hardware/fpga_core/tb_zncc_v5.sv") "ALL_PASS tb_zncc_v5"
Run-Tb "v5_legacy_exact" "-g2012" "tb_legacy_exact_v7" @(
    "hardware/fpga_core/ad_census7_omni.v", "hardware/fpga_core/fwd_line_swap_v5.v", "hardware/fpga_core/sgm_feedback_v5.v",
    "hardware/fpga_core/sgm_feedback_v6.v", "hardware/fpga_core/sgm_5path_wta_fused.v",
    "hardware/fpga_core/log2_q16_v5.v", "hardware/fpga_core/zncc11_refine_v5.v", "hardware/fpga_core/plane_gate_v5.v",
    "verification/v7_verify/tb_legacy_exact_v7.sv"
) "ALL_PASS tb_legacy_exact_v7"
Run-Tb "stream_v7" "-g2012" "tb_stream_v7" @(
    "hardware/pds_board_vga64/rtl/dvp_async_v6.v","hardware/fpga_sys/vts_servo_v7.v","hardware/fpga_sys/pair_ingress_v7.v","verification/v7_verify/tb_stream_v7.sv"
) "PASS stream_v7"
Run-Tb "sync_v7" "-g2012" "tb_sync_v7" @(
    "hardware/pds_board_vga64/live_uart_dual/rtl/i2c_master.v",
    "hardware/pds_board_vga64/live_uart_dual/rtl/ov5640_init_rom_v4.v",
    "hardware/pds_board_vga64/live_uart_dual/rtl/ov5640_dual_init_sync.v",
    "verification/v7_verify/tb_sync_v7.sv"
) "ALL_PASS tb_sync_v7"


# --- v5_audit suite (isolated into v61/legacy_reg) ---
Run-Tb "audit_latency_v7" "-g2012" "tb_review_latency_v7" @(
    "verification/v7_verify/tb_review_latency_v7.sv", "hardware/fpga_core/ad_census7_omni.v", "hardware/fpga_core/subpixel_lrc_med_omni.v",
    "hardware/fpga_core/ccl_3d_locator.v", "hardware/fpga_sys/stereo_sync_align.v", "hardware/fpga_sys/obstacle_5sector.v",
    "hardware/fpga_sys/udp_packet_framer.v", "hardware/fpga_sys/crc16_ccitt.v"
) "ALL_PASS tb_review_latency_v7"
Run-Tb "audit_tb_sgm_legacy" "-g2001" "tb_sgm_5path_wta_fused" @(
    "hardware/fpga_core/ad_census7_omni.v", "hardware/fpga_core/fwd_line_swap_v5.v", "hardware/fpga_core/sgm_feedback_v5.v",
    "hardware/fpga_core/sgm_feedback_v6.v", "hardware/fpga_core/sgm_5path_wta_fused.v", "hardware/fpga_core/tb_sgm_5path_wta_fused.v"
) "raw_err=0 med_err=0"
Run-Tb "audit_tb_frame_admit_v4" "-g2001" "tb_frame_admit_v4" ($TOP_RTL + @("hardware/fpga_sys/tb_frame_admit_v4.v")) "PASS"
Run-Tb "audit_tb_stereo_vision_top" "-g2001" "tb_stereo_vision_top" ($TOP_RTL + @("hardware/fpga_sys/tb_stereo_vision_top.v")) "PASS"
Run-Tb "audit_tb_ov5640_dual_init_sync" "-g2012" "tb_ov5640_dual_init_sync" @(
    "hardware/pds_board_vga64/live_uart_dual/rtl/i2c_master.v",
    "hardware/pds_board_vga64/live_uart_dual/rtl/ov5640_init_rom_v4.v",
    "hardware/pds_board_vga64/live_uart_dual/rtl/ov5640_dual_init_sync.v",
    "hardware/pds_board_vga64/live_uart_dual/sim/tb_ov5640_dual_init_sync.v"
) "PASS"

# --- v6_verify RTL suite (isolated into v61/legacy_reg) ---
Run-Tb "v6_tb_p0_units" "-g2012" "tb_p0_units_v6" @(
    "hardware/fpga_core/plane_gate_v5.v", "hardware/fpga_core/ccl_3d_locator.v", "hardware/fpga_core/fwd_line_swap_v5.v",
    "hardware/fpga_core/sgm_feedback_v5.v", "hardware/fpga_core/sgm_feedback_v6.v", "hardware/fpga_core/sgm_5path_wta_fused.v",
    "hardware/fpga_sys/static_pair_accum_v6.v", "hardware/fpga_sys/remap_scheduler_v6.v",
    "hardware/fpga_core/grid_lut_interp.v", "hardware/fpga_core/remap_bilinear.v", "verification/v6_verify/tb_p0_units_v6.sv"
) "PASS: tb_p0_units_v6"
Run-Tb "v6_tb_prod_join" "-g2012" "tb_prod_join_v6" ($TOP_RTL + @("hardware/fpga_sys/tb_prod_join_v6.sv")) "PASS: tb_prod_join_v6"
Run-Tb "right_v7" "-g2012" "tb_right_join_v7" ($TOP_RTL + @("verification/v7_verify/tb_right_join_v7.sv")) "PASS: tb_right_join_v7"
Run-Tb "v6_tb_p1_ii_equiv" "-g2012" "tb_p1_ii_equiv_v6" ($TOP_RTL + @("verification/v6_verify/tb_p1_ii_equiv_v6.sv")) "PASS: tb_p1_ii_equiv_v6"
Run-Tb "v6_tb_p2_com9_board" "-g2012" "tb_p2_com9_board_v6" @(
    "hardware/fpga_core/ad_census7_omni.v", "hardware/fpga_core/fwd_line_swap_v5.v", "hardware/fpga_core/sgm_feedback_v5.v",
    "hardware/fpga_core/sgm_feedback_v6.v", "hardware/fpga_core/sgm_5path_wta_fused.v", "hardware/fpga_sys/rect_join_v6.v",
    "hardware/fpga_sys/pair_timestamp_v6.v", "hardware/fpga_sys/uart_depth_replay_v6.v", "hardware/fpga_sys/frame_store_v6.v",
    "hardware/pds_board_vga64/rtl/dvp_async_v6.v", "hardware/pds_board_vga64/rtl/sccb_arb_v6.v", "verification/v6_verify/tb_p2_com9_board_v6.sv"
) "PASS: tb_p2_com9_board_v6"

# --- 01_code 615-file SHA-256 check ---
$total++
Write-Host "[$total] sha256_01_code_615 ..." -NoNewline
$shaOut = python -s -B -c "
import hashlib, pathlib
root = pathlib.Path('D:/FPGA')
lines = [l.strip() for l in (root/'verification/v5_audit/baseline_snapshot.sha256').read_text(encoding='utf-8').splitlines() if l.strip()]
ok = bad = miss = 0
for line in lines:
    h, rel = line.split(None, 1)
    p = root / rel.strip()
    if not p.exists(): miss += 1
    elif hashlib.sha256(p.read_bytes()).hexdigest().lower() == h.lower(): ok += 1
    else: bad += 1
print(f'SHA256 total={len(lines)} ok={ok} bad={bad} miss={miss}')
raise SystemExit(0 if (ok == len(lines) and bad == 0 and miss == 0) else 1)
" 2>&1
$shaExit = $LASTEXITCODE
($shaOut -join "`n") | Out-File -FilePath (Join-Path $outDir "sha256_01_code.log") -Encoding utf8
if ($shaExit -eq 0) { $passed++; Write-Host " PASS ($shaOut)" } else { $failed++; Write-Host " FAIL ($shaOut)" }

Write-Host "`n=== V7 COMPAT+SHORT WRAPPED REGRESSION SUMMARY: PASSED=$passed / TOTAL=$total (FAILED=$failed) ==="
if ($failed -ne 0) { exit 1 }
exit 0
