param(
    [string]$Port = "COM9",
    [int]$NumFrames = 8
)

$ErrorActionPreference = "Stop"
$script = Join-Path (Split-Path -Parent $MyInvocation.MyCommand.Path) "capture_real_box.py"
$outDir = "D:\FPGA\verification\board_test_kit\results\04_real_boxes"
New-Item -ItemType Directory -Force -Path $outDir | Out-Null

Write-Host "[B4-BOX] 启动四距离实物纸箱 ${NumFrames} 帧静态拍摄 (Port=$Port)..." -ForegroundColor Cyan
python -s -B -u $script --port $Port --n-frames $NumFrames --out-dir $outDir
exit $LASTEXITCODE
