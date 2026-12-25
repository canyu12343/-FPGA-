param(
    [string]$Port = "COM9",
    [int]$Frames = 20,
    [string]$Tag = "normal"
)

$ErrorActionPreference = "Stop"
$script = Join-Path (Split-Path -Parent $MyInvocation.MyCommand.Path) "com9_board_accept.py"
$outDir = "D:\FPGA\verification\board_test_kit\results\02_com9_acceptance"
New-Item -ItemType Directory -Force -Path $outDir | Out-Null

Write-Host "[B2-COM9] 启动 COM9 实板基础验收 (Port=$Port, Frames=$Frames, Tag=$Tag)..." -ForegroundColor Cyan
python -s -B -u $script --port $Port --frames $Frames --tag $Tag --out-dir $outDir
exit $LASTEXITCODE
