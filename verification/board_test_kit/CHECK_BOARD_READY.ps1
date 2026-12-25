Write-Host "==========================================================" -ForegroundColor Cyan
Write-Host "  盘古 200 (PG2L200H) 上板实测环境体检 (B 组自检)        " -ForegroundColor Cyan
Write-Host "==========================================================" -ForegroundColor Cyan

# 1. Prebuilt bitstreams
$sb1 = "D:\FPGA\.sim_out\board_kit_live_uart\prj_tasks\pnr_1\generate_bitstream\dual_ov5640_uart_top.sbit"
$sb2 = "D:\FPGA\.sim_out\board_kit_dual_uart_v6\prj_tasks\pnr_1\generate_bitstream\dual_uart_v6.sbit"
Write-Host "`n[1/4] 预编译比特流检查 (.sbit):" -ForegroundColor Yellow
Write-Host ("  - B1 基础双目传图固件 (dual_ov5640_uart_top.sbit) : " + $(if (Test-Path $sb1) { "READY (" + [math]::Round((Get-Item $sb1).Length/1MB,2) + " MB)" } else { "MISSING" }))
Write-Host ("  - B5 进阶片内视差固件 (dual_uart_v6.sbit)         : " + $(if (Test-Path $sb2) { "READY (" + [math]::Round((Get-Item $sb2).Length/1MB,2) + " MB)" } else { "MISSING" }))

# 2. PDS tools & Programmer service (port 65510)
$cdt = "D:\PDS_2025.2\PDS_2025.2-ads\bin\cdt_cfg.exe"
$p65510 = Get-NetTCPConnection -LocalPort 65510 -State Listen -ErrorAction SilentlyContinue
Write-Host "`n[2/4] 下载器服务检查 (PDS Programmer 127.0.0.1:65510):" -ForegroundColor Yellow
Write-Host ("  - cdt_cfg.exe       : " + $(if (Test-Path $cdt) { "OK" } else { "NOT FOUND" }))
Write-Host ("  - 65510 监听服务    : " + $(if ($p65510) { "READY (PID=" + $p65510[0].OwningProcess + ")" } else { "NOT RUNNING (请打开 PDS Programmer / Configuration!)" }))

# 3. Serial ports
$ports = [System.IO.Ports.SerialPort]::GetPortNames() | Sort-Object
Write-Host "`n[3/4] 串口设备检查:" -ForegroundColor Yellow
Write-Host ("  - 当前已识别串口    : " + $(if ($ports) { $ports -join ", " } else { "无" }))
Write-Host ("  - COM9 状态         : " + $(if ($ports -contains "COM9") { "READY (COM9 已上线!)" } else { "未检测到 COM9 (请接好 Type-C USB-UART 并给开发板上电，若为其他 COMx 请运行时输入实际端口号)" }))

# 4. Python deps
Write-Host "`n[4/4] Python 上位机依赖检查 (numpy + cv2):" -ForegroundColor Yellow
python -s -B -c "import site, sys; sys.path.append(site.getusersitepackages()); import numpy, cv2; print('  - numpy=' + numpy.__version__ + '  opencv=' + cv2.__version__ + '  READY!')"
Write-Host "`n[下一步] 请直接运行 D:\FPGA\verification\board_test_kit\START_TEST_MENU.ps1 按 B1 -> B2 -> B3 -> B4 -> B5 依次执行！" -ForegroundColor Green
