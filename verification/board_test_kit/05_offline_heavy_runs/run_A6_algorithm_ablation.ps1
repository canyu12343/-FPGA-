param(
    [int]$PerDistLight = 3,
    [int]$Seed = 555001
)

$ErrorActionPreference = "Continue"
$script = Join-Path (Split-Path -Parent $MyInvocation.MyCommand.Path) "ablation_suite_v61.py"
$resDir = "D:\FPGA\verification\board_test_kit\results\A6_algorithm_ablation"
New-Item -ItemType Directory -Force -Path $resDir | Out-Null

Write-Host "[A6-ABLATION] 启动全维度算法消融实验 (VGA/960x540/720p, Q4/Q6, ZNCC开关, 单帧vs8帧融合)..." -ForegroundColor Cyan
python -s -B -u $script --seed $Seed --per-dist-light $PerDistLight --out-dir $resDir *>&1 | Tee-Object -FilePath "$resDir\ablation_run.log"
exit $LASTEXITCODE
