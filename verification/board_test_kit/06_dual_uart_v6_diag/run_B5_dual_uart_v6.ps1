param(
    [string]$Port = "COM9",
    [int]$Count = 15,
    [switch]$SkipProgram,
    [string]$PdsBin = "D:\PDS_2025.2\PDS_2025.2-ads\bin",
    [string]$CfgHost = "127.0.0.1",
    [int]$CfgPort = 65510
)

$ErrorActionPreference = "Stop"
$scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$progTcl   = Join-Path $scriptDir "prog_dual_uart_v6.tcl"
$sbitPath  = "D:\FPGA\.sim_out\board_kit_dual_uart_v6\prj_tasks\pnr_1\generate_bitstream\dual_uart_v6.sbit"
$outDir    = "D:\FPGA\verification\board_test_kit\results\06_dual_uart_v6_diag"
New-Item -ItemType Directory -Force -Path $outDir | Out-Null

if (-not (Test-Path $sbitPath)) {
    Write-Host "[FAIL] 未找到 dual_uart_v6.sbit，请先编译: $sbitPath" -ForegroundColor Red
    exit 1
}

if (-not $SkipProgram) {
    Write-Host "[B5-1/2] 烧录进阶版片内视差重放固件 dual_uart_v6.sbit (${CfgHost}:${CfgPort})..." -ForegroundColor Cyan
    & "$PdsBin\cdt_cfg.exe" -ip $CfgHost -port $CfgPort -file $progTcl *>&1 | Tee-Object -FilePath "$outDir\prog_dual_uart_v6.log"
    if ($LASTEXITCODE -ne 0) {
        Write-Host "[FAIL] 烧录失败，请确认 PDS Programmer 服务已开启并监听端口 ${CfgPort}。" -ForegroundColor Red
        exit $LASTEXITCODE
    }
    Start-Sleep -Seconds 2
}

Write-Host "[B5-2/2] 接收 dual_uart_v6 硬件诊断包 (24B CRC16 + 真实 dline 同步差 + D32 Q6 重放 CRC)..." -ForegroundColor Cyan
Write-Host "         （提示：烧录后约 1 秒自动重放首帧，按板上 KEY(C23) 可再次触发重放！）" -ForegroundColor DarkGray
python -s -B -u "D:\FPGA\software\host_pc\com9_verify_v6.py" --port $Port --count $Count --out-dir $outDir *>&1 | Tee-Object -FilePath "$outDir\com9_verify_v6_live.log"
exit $LASTEXITCODE
