$ErrorActionPreference = "Continue"
$pdsShell = "D:\PDS_2025.2\PDS_2025.2-ads\bin\pds_shell.exe"
$kitDir   = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$resDir   = "D:\FPGA\verification\board_test_kit\results\A7_board_bitstreams"
New-Item -ItemType Directory -Force -Path $resDir | Out-Null

$fail = 0
Write-Host "`n[A7-1/2] 预编译基础板卡固件 dual_ov5640_uart_top (正像+曝光联锁+COM9双目流)..." -ForegroundColor Cyan
& $pdsShell -file "$kitDir\01_build_and_program\build_live_uart_v5.tcl" *>&1 | Tee-Object -FilePath "$resDir\build_live_uart_v5.log" | Out-Null
$rc1 = $LASTEXITCODE
if ($rc1 -ne 0) { $fail++ }
$sb1 = "D:\FPGA\.sim_out\board_kit_live_uart\prj_tasks\pnr_1\generate_bitstream\dual_ov5640_uart_top.sbit"
Write-Host "[A7-1/2] rc=$rc1 sbit_exists=$(Test-Path $sb1)" -ForegroundColor Green

Write-Host "`n[A7-2/2] 预编译进阶板卡固件 dual_uart_v6 (片内 D32 Q6 冻结帧重放 + 24B CRC16 诊断)..." -ForegroundColor Cyan
& $pdsShell -file "$kitDir\05_offline_heavy_runs\build_dual_uart_v6.tcl" *>&1 | Tee-Object -FilePath "$resDir\build_dual_uart_v6.log" | Out-Null
$rc2 = $LASTEXITCODE
if ($rc2 -ne 0) { $fail++ }
$sb2 = "D:\FPGA\.sim_out\board_kit_dual_uart_v6\prj_tasks\pnr_1\generate_bitstream\dual_uart_v6.sbit"
foreach ($r in (Get-ChildItem -Path "D:\FPGA\.sim_out\board_kit_dual_uart_v6" -Recurse -Include *.snr,*.ror,*.rtr -ErrorAction SilentlyContinue)) {
    Copy-Item -Force $r.FullName $resDir
}
Write-Host "[A7-2/2] rc=$rc2 sbit_exists=$(Test-Path $sb2)" -ForegroundColor Green
exit $fail
