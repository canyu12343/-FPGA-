param(
    [int]$CountPerDist = 100,
    [int]$Seed = 20261219
)

# =============================================================================
# A5: 第二组完全独立随机种子 400 场景泛化验证 + 标定残差压力测试
#   1) 独立种子 seed=20261219 (与 A4 完全不重叠，累计 800 个独立未见场景!)
#   2) 标定扰动极限压力集 (dy=±0.20px, d_cx=±1.50px 主点偏移 + 极线竖直残差!)
# =============================================================================
$ErrorActionPreference = "Continue"
$resDir = "D:\FPGA\verification\board_test_kit\results\A5_second_unseen_and_calib_stress"
New-Item -ItemType Directory -Force -Path $resDir | Out-Null

$fail = 0
Push-Location D:\FPGA

Write-Host "`n[A5-1/2] 第二独立种子 400 场景冻结盲测 (v61_full, seed=$Seed, dy=±0.15)..." -ForegroundColor Cyan
python -s -B -u verification\sim_python\contest_v61.py `
    --suite unseen_frozen --mode v61_full `
    --width 1280 --height 720 --dmax 96 --frac 6 `
    --unseen-count $CountPerDist --unseen-seed $Seed `
    --dy-max 0.15 --dcx-max 0.0 `
    --out-dir $resDir --tag "unseen400_v61_full_s${Seed}" *>&1 | Tee-Object -FilePath "$resDir\unseen400_v61_full_s${Seed}.log"
if ($LASTEXITCODE -ne 0) { $fail++ }

Write-Host "`n[A5-2/2] 强标定扰动压力盲测 (v61_full vs joint_H, 200 场景, dy=±0.20px, d_cx=±1.50px)..." -ForegroundColor Cyan
foreach ($m in @("v61_full", "joint_H")) {
    python -s -B -u verification\sim_python\contest_v61.py `
        --suite unseen_frozen --mode $m `
        --width 1280 --height 720 --dmax 96 --frac 6 `
        --unseen-count 50 --unseen-seed 20261221 `
        --dy-max 0.20 --dcx-max 1.50 `
        --out-dir $resDir --tag "calib_stress200_${m}" *>&1 | Tee-Object -FilePath "$resDir\calib_stress200_${m}.log"
    if ($LASTEXITCODE -ne 0) { $fail++ }
}

Pop-Location
Write-Host "`n[A5] 全部泛化与标定扰动压力测试完成！结果目录: $resDir" -ForegroundColor Green
exit $fail
