param(
    [int]$CountPerDist = 100,
    [int]$Seed = 20261217,
    [string[]]$Modes = @("v61_full", "joint_H", "v5_baseline")
)

$ErrorActionPreference = "Continue"
$resDir = "D:\FPGA\verification\board_test_kit\results\A4_blind_400_seed20261217"
New-Item -ItemType Directory -Force -Path $resDir | Out-Null

$fail = 0
Push-Location D:\FPGA
foreach ($mode in $Modes) {
    $tag = "unseen400_${mode}_s${Seed}"
    Write-Host "`n================================================================" -ForegroundColor Cyan
    Write-Host "[A4-BLIND400] 启动 400 场景冻结未见集盲测: mode=$mode seed=$Seed (${CountPerDist}/距离)" -ForegroundColor Cyan
    Write-Host "================================================================" -ForegroundColor Cyan
    $t0 = Get-Date
    python -s -B -u verification\sim_python\contest_v61.py `
        --suite unseen_frozen `
        --mode $mode `
        --width 1280 --height 720 --dmax 96 --frac 6 `
        --unseen-count $CountPerDist `
        --unseen-seed $Seed `
        --out-dir $resDir `
        --tag $tag *>&1 | Tee-Object -FilePath "$resDir\${tag}.log"
    if ($LASTEXITCODE -ne 0) { $fail++ }
    $dt = [math]::Round(((Get-Date) - $t0).TotalMinutes, 1)
    Write-Host "[A4-BLIND400] mode=$mode 完成 (${dt} min)" -ForegroundColor Green
}
Pop-Location
Write-Host "`n全部盲测结果（CSV/JSONL/summary/freeze_manifest）已保存至: $resDir" -ForegroundColor Green
exit $fail
