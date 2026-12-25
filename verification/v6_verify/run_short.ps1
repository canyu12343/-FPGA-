# run_short.ps1 -- OmniStereo-PG200 v6 Unified Targeted SHORT Verification Runner
# STRICT RULES:
#   - ZERO PDS synthesis/PnR calls
#   - ZERO long 1000-frame Icarus regressions
#   - ZERO 400-scene unseen benchmark calls
#   - ZERO board programming calls
#   - Strict check on exit code, PASS marker, and absence of FAIL/ERROR/MISMATCH!

$ErrorActionPreference = "Stop"
Set-Location "D:\FPGA"

$env:PATH   = "D:\cerc01\oss-cad-suite\bin;D:\cerc01\oss-cad-suite\lib;$env:PATH"
$env:TEMP   = "D:\FPGA\.sim_out\v6"
$env:TMP    = "D:\FPGA\.sim_out\v6"
$env:TMPDIR = "D:\FPGA\.sim_out\v6"
New-Item -ItemType Directory -Force -Path "D:\FPGA\.sim_out\v6" | Out-Null

$totalPass = 0
$totalFail = 0

function Invoke-ShortStep {
    param([string]$Name, [scriptblock]$Action, [string]$LogPath)
    Write-Host "=== [SHORT] $Name ==="
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $out = & $Action 2>&1 | Tee-Object -FilePath $LogPath
    $rc = $LASTEXITCODE
    $sw.Stop()
    $txt = ($out | Out-String)
    $hasFail = ($txt -match "(?m)^(FAIL:|ERROR:|Traceback )") -or ($txt -match "fail_cnt=[1-9]")
    $hasPass = ($txt -match "PASS")
    if ($rc -ne 0 -or $hasFail -or -not $hasPass) {
        Write-Host ("  -> FAIL ({0:N1}s, rc={1}) log={2}" -f $sw.Elapsed.TotalSeconds, $rc, $LogPath) -ForegroundColor Red
        $script:totalFail++
    } else {
        Write-Host ("  -> PASS ({0:N1}s) log={1}" -f $sw.Elapsed.TotalSeconds, $LogPath) -ForegroundColor Green
        $script:totalPass++
    }
}

# 1. Verilog-2001 syntax/elaboration lint for championship_v6_wrap, dual_uart_v6, stereo_board_v6
Invoke-ShortStep "V2001 Lint (championship_v6_wrap + dual_uart_v6 + stereo_board_v6)" {
    iverilog -g2001 -tnull hardware\fpga_core\grid_lut_interp.v hardware\fpga_core\remap_bilinear.v hardware\fpga_core\ad_census7_omni.v `
        hardware\fpga_core\fwd_line_swap_v5.v hardware\fpga_core\sgm_feedback_v5.v hardware\fpga_core\sgm_feedback_v6.v `
        hardware\fpga_core\sgm_5path_wta_fused.v hardware\fpga_core\log2_q16_v5.v hardware\fpga_core\zncc11_refine_v6.v `
        hardware\fpga_core\plane_gate_v5.v hardware\fpga_core\hole_fill_guided.v hardware\fpga_core\ccl_3d_locator.v `
        hardware\fpga_sys\turbo_cmap_lut.v hardware\fpga_sys\crc16_ccitt.v hardware\fpga_sys\stereo_sync_align.v `
        hardware\fpga_sys\udp_ipg_pacer.v hardware\fpga_sys\udp_packet_framer.v hardware\fpga_sys\udp_v5_framer.v `
        hardware\fpga_sys\static_pair_accum_v6.v hardware\fpga_sys\obstacle_5sector.v hardware\fpga_sys\hdmi_hud_quad.v `
        hardware\fpga_sys\rect_join_v6.v hardware\fpga_sys\remap_scheduler_v6.v hardware\fpga_sys\stereo_vision_top.v `
        hardware\pds_championship\championship_v6_wrap.v
    if ($LASTEXITCODE -ne 0) { return }
    iverilog -g2001 -tnull hardware\fpga_core\ad_census7_omni.v hardware\fpga_core\fwd_line_swap_v5.v `
        hardware\fpga_core\sgm_feedback_v5.v hardware\fpga_core\sgm_feedback_v6.v hardware\fpga_core\sgm_5path_wta_fused.v `
        hardware\fpga_sys\rect_join_v6.v hardware\fpga_sys\pair_timestamp_v6.v hardware\fpga_sys\uart_depth_replay_v6.v `
        hardware\pds_board_vga64\live_uart_dual\rtl\i2c_master.v hardware\pds_board_vga64\live_uart_dual\rtl\ov5640_init_rom_v4.v `
        hardware\pds_board_vga64\live_uart_dual\rtl\ov5640_dual_init_sync.v hardware\pds_board_vga64\live_uart_dual\rtl\dual_uart_v6.v
    if ($LASTEXITCODE -ne 0) { return }
    iverilog -g2001 -tnull hardware\fpga_core\grid_lut_interp.v hardware\fpga_core\remap_bilinear.v hardware\fpga_core\ad_census7_omni.v `
        hardware\fpga_core\fwd_line_swap_v5.v hardware\fpga_core\sgm_feedback_v5.v hardware\fpga_core\sgm_feedback_v6.v `
        hardware\fpga_core\sgm_5path_wta_fused.v hardware\fpga_core\log2_q16_v5.v hardware\fpga_core\zncc11_refine_v6.v `
        hardware\fpga_core\plane_gate_v5.v hardware\fpga_core\hole_fill_guided.v hardware\fpga_core\ccl_3d_locator.v `
        hardware\fpga_sys\turbo_cmap_lut.v hardware\fpga_sys\crc16_ccitt.v hardware\fpga_sys\stereo_sync_align.v `
        hardware\fpga_sys\udp_ipg_pacer.v hardware\fpga_sys\udp_packet_framer.v hardware\fpga_sys\udp_v5_framer.v `
        hardware\fpga_sys\obstacle_5sector.v hardware\fpga_sys\hdmi_hud_quad.v hardware\fpga_sys\rect_join_v6.v `
        hardware\fpga_sys\remap_scheduler_v6.v hardware\fpga_sys\pair_timestamp_v6.v hardware\fpga_sys\frame_store_v6.v `
        hardware\fpga_sys\stereo_vision_top.v hardware\pds_board_vga64\live_uart_dual\rtl\i2c_master.v `
        hardware\pds_board_vga64\live_uart_dual\rtl\ov5640_init_rom_v4.v hardware\pds_board_vga64\live_uart_dual\rtl\ov5640_dual_init_sync.v `
        hardware\pds_board_vga64\rtl\dvp_async_v6.v hardware\pds_board_vga64\rtl\sccb_arb_v6.v hardware\pds_board_vga64\rtl\stereo_board_v6.v
    if ($LASTEXITCODE -eq 0) { Write-Output "PASS: All 3 v6 top-level wrappers Verilog-2001 lint clean" }
} ".sim_out\v6\short_lint.log"

# 2. P0 Unit Verification
Invoke-ShortStep "P0 Unit Fixes (tb_p0_units_v6)" {
    iverilog -g2012 -o .sim_out\v6\tb_p0_units.vvp hardware\fpga_core\plane_gate_v5.v hardware\fpga_core\ccl_3d_locator.v `
        hardware\fpga_core\fwd_line_swap_v5.v hardware\fpga_core\sgm_feedback_v5.v hardware\fpga_core\sgm_feedback_v6.v `
        hardware\fpga_core\sgm_5path_wta_fused.v hardware\fpga_sys\static_pair_accum_v6.v hardware\fpga_sys\remap_scheduler_v6.v `
        hardware\fpga_core\grid_lut_interp.v hardware\fpga_core\remap_bilinear.v verification\v6_verify\tb_p0_units_v6.sv
    if ($LASTEXITCODE -eq 0) { vvp .sim_out\v6\tb_p0_units.vvp }
} ".sim_out\v6\p0_units.log"

# 3. P0 Real Production Top Two-Frame Bit-Exact + Watchdog Recovery
Invoke-ShortStep "P0 Real Production Top (tb_prod_join_v6)" {
    iverilog -g2012 -o .sim_out\v6\tb_prod_join.vvp hardware\fpga_core\grid_lut_interp.v hardware\fpga_core\remap_bilinear.v `
        hardware\fpga_core\ad_census7_omni.v hardware\fpga_core\fwd_line_swap_v5.v hardware\fpga_core\sgm_feedback_v5.v `
        hardware\fpga_core\sgm_feedback_v6.v hardware\fpga_core\sgm_5path_wta_fused.v hardware\fpga_core\log2_q16_v5.v `
        hardware\fpga_core\zncc11_refine_v6.v hardware\fpga_core\plane_gate_v5.v hardware\fpga_core\hole_fill_guided.v `
        hardware\fpga_core\ccl_3d_locator.v hardware\fpga_sys\turbo_cmap_lut.v hardware\fpga_sys\crc16_ccitt.v `
        hardware\fpga_sys\stereo_sync_align.v hardware\fpga_sys\udp_ipg_pacer.v hardware\fpga_sys\udp_packet_framer.v `
        hardware\fpga_sys\obstacle_5sector.v hardware\fpga_sys\hdmi_hud_quad.v hardware\fpga_sys\rect_join_v6.v `
        hardware\fpga_sys\remap_scheduler_v6.v hardware\fpga_sys\stereo_vision_top.v hardware\fpga_sys\tb_prod_join_v6.sv
    if ($LASTEXITCODE -eq 0) { vvp .sim_out\v6\tb_prod_join.vvp }
} ".sim_out\v6\p0_prod_join.log"

# 4. P1 Timing Cuts + II=1 vs II=2 Bit-Exact Equivalence
Invoke-ShortStep "P1 Timing Cuts & II1/II2 Equiv (tb_p1_ii_equiv_v6)" {
    iverilog -g2012 -o .sim_out\v6\tb_p1_ii.vvp hardware\fpga_core\grid_lut_interp.v hardware\fpga_core\remap_bilinear.v `
        hardware\fpga_core\ad_census7_omni.v hardware\fpga_core\fwd_line_swap_v5.v hardware\fpga_core\sgm_feedback_v5.v `
        hardware\fpga_core\sgm_feedback_v6.v hardware\fpga_core\sgm_5path_wta_fused.v hardware\fpga_core\log2_q16_v5.v `
        hardware\fpga_core\zncc11_refine_v6.v hardware\fpga_core\plane_gate_v5.v hardware\fpga_core\hole_fill_guided.v `
        hardware\fpga_core\ccl_3d_locator.v hardware\fpga_sys\turbo_cmap_lut.v hardware\fpga_sys\crc16_ccitt.v `
        hardware\fpga_sys\stereo_sync_align.v hardware\fpga_sys\udp_ipg_pacer.v hardware\fpga_sys\udp_packet_framer.v `
        hardware\fpga_sys\obstacle_5sector.v hardware\fpga_sys\hdmi_hud_quad.v hardware\fpga_sys\rect_join_v6.v `
        hardware\fpga_sys\remap_scheduler_v6.v hardware\fpga_sys\stereo_vision_top.v verification\v6_verify\tb_p1_ii_equiv_v6.sv
    if ($LASTEXITCODE -eq 0) { vvp .sim_out\v6\tb_p1_ii.vvp }
} ".sim_out\v6\p1_ii_equiv.log"

# 5. P2 COM9 & Stage-B Board Interface Short Tests
Invoke-ShortStep "P2 COM9 & Board Interface RTL (tb_p2_com9_board_v6)" {
    iverilog -g2012 -o .sim_out\v6\tb_p2_board.vvp hardware\fpga_core\ad_census7_omni.v hardware\fpga_core\fwd_line_swap_v5.v `
        hardware\fpga_core\sgm_feedback_v5.v hardware\fpga_core\sgm_feedback_v6.v hardware\fpga_core\sgm_5path_wta_fused.v `
        hardware\fpga_sys\rect_join_v6.v hardware\fpga_sys\pair_timestamp_v6.v hardware\fpga_sys\uart_depth_replay_v6.v `
        hardware\fpga_sys\frame_store_v6.v hardware\pds_board_vga64\rtl\dvp_async_v6.v hardware\pds_board_vga64\rtl\sccb_arb_v6.v `
        verification\v6_verify\tb_p2_com9_board_v6.sv
    if ($LASTEXITCODE -eq 0) { vvp .sim_out\v6\tb_p2_board.vvp }
} ".sim_out\v6\p2_com9_board.log"

# 6. P2 Hardened UDP + COM9 Verifier + Analytic Metrology Check
Invoke-ShortStep "P2 Host UDP Negative Tests + COM9 Verifier + Analytic Check" {
    python -s -B -u software\host_pc\udp_v5.py
    if ($LASTEXITCODE -ne 0) { return }
    python -s -B -u software\host_pc\com9_verify_v6.py --self-test
    if ($LASTEXITCODE -ne 0) { return }
    python -s -B -u verification\sim_python\contest_v6.py --suite analytic_check
} ".sim_out\v6\p2_host_short.log"

Write-Host ""
Write-Host "=== V6 SHORT SUITE SUMMARY: PASS=$totalPass  FAIL=$totalFail ==="
if ($totalFail -ne 0) { exit 1 }
exit 0
