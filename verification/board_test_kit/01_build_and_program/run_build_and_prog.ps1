param(
    [switch]$Rebuild,
    [switch]$SkipProgram,
    [string]$PdsBin = "D:\PDS_2025.2\PDS_2025.2-ads\bin",
    [string]$CfgHost = "127.0.0.1",
    [int]$CfgPort = 65510
)

$ErrorActionPreference = "Stop"
$scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$buildTcl  = Join-Path $scriptDir "build_live_uart_v5.tcl"
$progTcl   = Join-Path $scriptDir "prog_live_uart_v5.tcl"
$sbitPath  = "D:\FPGA\.sim_out\board_kit_live_uart\prj_tasks\pnr_1\generate_bitstream\dual_ov5640_uart_top.sbit"
$logDir    = "D:\FPGA\verification\board_test_kit\results\01_build_and_program"
New-Item -ItemType Directory -Force -Path $logDir | Out-Null

if ($Rebuild -or -not (Test-Path $sbitPath)) {
    Write-Host "[1/2] 正在调用 PDS 2025.2 编译 dual_ov5640_uart_top (v5/v6.1 正像+曝光联锁)..." -ForegroundColor Cyan
    $t0 = Get-Date
    & "$PdsBin\pds_shell.exe" -file $buildTcl *>&1 | Tee-Object -FilePath "$logDir\build_live_uart_v5.log"
    if ($LASTEXITCODE -ne 0) {
        Write-Host "[FAIL] PDS 编译失败，请查看 $logDir\build_live_uart_v5.log" -ForegroundColor Red
        exit $LASTEXITCODE
    }
    $dt = [math]::Round(((Get-Date) - $t0).TotalSeconds, 1)
    Write-Host "[OK] 比特流编译完成 (${dt}s): $sbitPath" -ForegroundColor Green
} else {
    Write-Host "[1/2] 已存在编译好的比特流，跳过编译（如需重编请加 -Rebuild）: $sbitPath" -ForegroundColor Yellow
}

if (-not (Test-Path $sbitPath)) {
    Write-Host "[FAIL] 未找到 .sbit 文件: $sbitPath" -ForegroundColor Red
    exit 1
}

if ($SkipProgram) {
    Write-Host "[2/2] 已指定 -SkipProgram，跳过 JTAG 烧录。" -ForegroundColor Yellow
    exit 0
}

Write-Host "[2/2] 正在通过 cdt_cfg.exe (${CfgHost}:${CfgPort}) 烧录至盘古 200..." -ForegroundColor Cyan
Write-Host "      （请确认已打开 PDS Configuration/Programmer 服务，端口 ${CfgPort}）" -ForegroundColor DarkGray
& "$PdsBin\cdt_cfg.exe" -ip $CfgHost -port $CfgPort -file $progTcl *>&1 | Tee-Object -FilePath "$logDir\prog_live_uart_v5.log"
if ($LASTEXITCODE -ne 0) {
    Write-Host "[FAIL] 烧录失败，请检查 JTAG 连线与 PDS Programmer 服务是否打开。" -ForegroundColor Red
    exit $LASTEXITCODE
}
Write-Host "[PASS] 烧录成功！下一步请运行 02_com9_acceptance\com9_board_accept.py。" -ForegroundColor Green
