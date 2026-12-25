param(
    [string]$Port = "COM9",
    [int]$Cols = 9,
    [int]$Rows = 6,
    [double]$SquareMm = 24.0
)

$ErrorActionPreference = "Stop"
$script = Join-Path (Split-Path -Parent $MyInvocation.MyCommand.Path) "capture_calib_pairs.py"
$outDir = "D:\FPGA\verification\board_test_kit\results\03_calib_pairs"
New-Item -ItemType Directory -Force -Path $outDir | Out-Null

Write-Host "[B3-CALIB] 启动双目棋盘格标定采集 (Port=$Port, 内角点=${Cols}x${Rows}, 方格=${SquareMm}mm)..." -ForegroundColor Cyan
python -s -B -u $script --port $Port --cols $Cols --rows $Rows --square-mm $SquareMm --out-dir $outDir
exit $LASTEXITCODE
