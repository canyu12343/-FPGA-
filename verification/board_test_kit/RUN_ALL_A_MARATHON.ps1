param(
    [switch]$SkipPDS,
    [string[]]$OnlyStages = @()
)
$OnlyStages = @($OnlyStages | ForEach-Object { $_ -split ',' } | ForEach-Object { $_.Trim().ToUpper() } | Where-Object { $_ -ne '' })

# =============================================================================
# RUN_ALL_A_MARATHON.ps1 — OmniStereo-PG200 v6.1 一键无人值守长程挂机总控
#
# 特点：
#   - 零交互、无需守候，适合通宵/多日连续挂机运行（总耗时约 8~12 小时）
#   - 永不清理 .sim_out，100% 保留所有原始编译与仿真产物
#   - 阶段故障隔离：任何单个子任务异常不会中断后续阶段
#   - 实时刷新 D:\FPGA\board_test_kit\results\MARATHON_STATUS.md 进度看板
#
# 执行顺序（从快到慢、最高信息密度优先）：
#   A1 全量 RTL 回归 + 1000 帧合同压测 (~15m)
#   A3 Verilator 真实 1280x720 D96 Q6 连续 3 帧吞吐 (II=1 & II=2, ~15m)
#   A6 8 组全维度算法消融实验 (含单帧 vs 8 帧静态融合, ~45m)
#   A7 预编译两版板载 .sbit 固件 (live_uart_v5 + dual_uart_v6, ~15m)
#   A4 400 场景冻结未见集盲测 seed=20261217 (v61_full vs joint_H vs v5, ~75m)
#   A5 第二独立种子 400 场景 + 强标定扰动 200 场景压力测试 (~75m)
#   A2 PDS 2025.2 10 组全流程硅片矩阵 (3种子 9.5ns + 9.09ns + 8.70ns + II=1 + board, ~5-6h)
#   A8 01_code 615 文件 SHA-256 与全量产物清单封箱 (~1m)
# =============================================================================
$ErrorActionPreference = "Continue"
$kitDir   = Split-Path -Parent $MyInvocation.MyCommand.Path
$runDir   = Join-Path $kitDir "05_offline_heavy_runs"
$resDir   = Join-Path $kitDir "results"
New-Item -ItemType Directory -Force -Path $resDir | Out-Null
$statusMd = Join-Path $resDir "MARATHON_STATUS.md"

$tAll0 = Get-Date
$stages = @(
    @{ Id="A1"; Name="全量RTL回归(D32+D96非旁路 + 1000帧合同 + 01_code)"; Script="run_A1_rtl_full_regression.ps1"; Args=@{} },
    @{ Id="A3"; Name="Verilator真实1280x720连续3帧吞吐(II=1 & II=2)";   Script="run_A3_verilator_720p.ps1";       Args=@{ Frames = 3 } },
    @{ Id="A6"; Name="8配置算法消融实验(含Q4/Q6/ZNCC/8帧融合)";         Script="run_A6_algorithm_ablation.ps1";   Args=@{ PerDistLight = 3 } },
    @{ Id="A7"; Name="预编译双版板卡固件(live_uart_v5 + dual_uart_v6)";  Script="run_A7_board_bitstreams.ps1";     Args=@{} },
    @{ Id="A4"; Name="400场景冻结盲测 #1 (seed=20261217, 3模式对比)";    Script="run_A4_blind_400_benchmark.ps1";  Args=@{} },
    @{ Id="A5"; Name="400场景独立盲测 #2 (seed=20261219) + 标定扰动200"; Script="run_A5_second_unseen_400.ps1";    Args=@{} },
    @{ Id="A2"; Name="PDS 2025.2 10组全流程PnR矩阵(3种子+II=1+110MHz)"; Script="run_A2_pds_full_matrix.ps1";      Args=@{} },
    @{ Id="A8"; Name="01_code完整性与全部产物SHA-256封箱清单";           Script="run_A8_stress_and_manifest.ps1";  Args=@{} }
)

$records = @()
foreach ($s in $stages) {
    $records += [PSCustomObject]@{ Id=$s.Id; Name=$s.Name; Status="PENDING"; RC="-"; Start="-"; End="-"; Mins="-" }
}

function Write-StatusBoard {
    $lines = @(
        "# OmniStereo-PG200 v6.1 A 组无人值守马拉松进度看板",
        "",
        "- 启动时间：$($tAll0.ToString('yyyy-MM-dd HH:mm:ss'))",
        "- 最后刷新：$(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')",
        "- 已运行总时长：$([math]::Round(((Get-Date) - $tAll0).TotalMinutes, 1)) 分钟",
        "",
        "| 阶段 | 任务内容 | 状态 | 退出码 | 开始 | 结束 | 耗时(分) |",
        "|---|---|---|---|---|---|---:|"
    )
    foreach ($r in $records) {
        $lines += "| $($r.Id) | $($r.Name) | **$($r.Status)** | $($r.RC) | $($r.Start) | $($r.End) | $($r.Mins) |"
    }
    $lines -join "`r`n" | Out-File -FilePath $statusMd -Encoding utf8
}

Write-StatusBoard
Write-Host "========================================================================" -ForegroundColor Yellow
Write-Host "  OmniStereo-PG200 A 组无人值守全量马拉松启动！($(Get-Date -Format 'yyyy-MM-dd HH:mm:ss'))" -ForegroundColor Yellow
Write-Host "  实时进度看板: $statusMd" -ForegroundColor Yellow
Write-Host "========================================================================" -ForegroundColor Yellow

for ($i = 0; $i -lt $stages.Count; $i++) {
    $s = $stages[$i]
    $r = $records[$i]
    if (($SkipPDS -and ($s.Id -eq "A2" -or $s.Id -eq "A7")) -or ($OnlyStages.Count -gt 0 -and ($OnlyStages -notcontains $s.Id))) {
        $r.Status = "SKIPPED"
        Write-StatusBoard
        continue
    }
    $t0 = Get-Date
    $r.Status = "RUNNING"
    $r.Start  = $t0.ToString("HH:mm:ss")
    Write-StatusBoard

    Write-Host "`n>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>" -ForegroundColor Cyan
    Write-Host "  [$($s.Id)] 开始执行: $($s.Name)  ($($r.Start))" -ForegroundColor Cyan
    Write-Host ">>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>" -ForegroundColor Cyan

    $scriptPath = Join-Path $runDir $s.Script
    $rc = 0
    try {
        $aList = $s.Args
        & $scriptPath @aList
        $rc = $LASTEXITCODE
    } catch {
        Write-Host "[$($s.Id)] 捕获异常: $($_.Exception.Message)" -ForegroundColor Red
        $rc = 999
    }

    $t1 = Get-Date
    $r.End    = $t1.ToString("HH:mm:ss")
    $r.Mins   = [math]::Round(($t1 - $t0).TotalMinutes, 1)
    $r.RC     = "$rc"
    $r.Status = if ($rc -eq 0) { "PASS" } else { "CHECK(rc=$rc)" }
    Write-StatusBoard
}

Write-Host "`n========================================================================" -ForegroundColor Green
Write-Host "  A 组全部 8 阶段马拉松执行完毕！总耗时: $([math]::Round(((Get-Date) - $tAll0).TotalHours, 2)) 小时" -ForegroundColor Green
Write-Host "  进度看板: $statusMd" -ForegroundColor Green
Write-Host "  结果目录: $resDir" -ForegroundColor Green
Write-Host "========================================================================" -ForegroundColor Green
Get-Content $statusMd
