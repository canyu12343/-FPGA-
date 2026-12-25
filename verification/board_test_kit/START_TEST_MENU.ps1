$kit = Split-Path -Parent $MyInvocation.MyCommand.Path

function Show-Menu {
    Clear-Host
    Write-Host "======================================================================" -ForegroundColor Cyan
    Write-Host "   OmniStereo-PG200  独立全量验证 & 上板实测一键启动台 (v6.1)         " -ForegroundColor Cyan
    Write-Host "======================================================================" -ForegroundColor Cyan
    Write-Host ""
    Write-Host "  [A 组 · 无需开发板 · 电脑挂机自动跑的“全量大规模验证”（不删 .sim_out）]" -ForegroundColor Yellow
    Write-Host "    A   - 【一键全自动马拉松】依次跑完 A1 -> A3 -> A6 -> A7 -> A4 -> A5 -> A2 -> A8 (约 8~12 小时)"
    Write-Host "    A1  - 全量 RTL 回归 (D32+D96 非旁路对拍 + 1000帧合同压测 + 01_code SHA256, ~15分)"
    Write-Host "    A2  - PDS 2025.2 10组全流程PnR矩阵 (3种子9.5ns + 9.09ns + 8.70ns + II=1 + board, ~5-6小时)"
    Write-Host "    A3  - Verilator 真实 1280x720 D96 Q6 连续3帧吞吐证明 (II=1 & II=2, ~15分)"
    Write-Host "    A4  - 400场景冻结盲测 #1 (seed=20261217, v61_full vs joint_H vs v5, ~75分)"
    Write-Host "    A5  - 400场景独立盲测 #2 (seed=20261219) + 强标定扰动200场景压力测试 (~75分)"
    Write-Host "    A6  - 8配置全面算法消融实验 (VGA/960/720p, Q4/Q6, ZNCC开关, 单帧vs8帧融合, ~45分)"
    Write-Host "    A7  - 预编译两版板载固件 .sbit (live_uart_v5 + dual_uart_v6 片内重放版, ~15分)"
    Write-Host "    A8  - 生成 01_code 615文件完整性 & 全部 results/ SHA-256 封箱清单 (~1分)"
    Write-Host ""
    Write-Host "  [B 组 · 需要连接盘古 200 开发板 · 实物上板实测]" -ForegroundColor Green
    Write-Host "    B0  - 上板前自检 (查 .sbit / PDS Programmer 65510 / 串口 COM9 / Python 依赖)"
    Write-Host "    B1  - 烧录最新实时双目正像+曝光联锁固件 (live_uart_v5，已预编好秒烧!)"
    Write-Host "    B2  - COM9 串口实板验收 (CRC/正像/曝光锁/噪声/同步偏差, ~1分钟)"
    Write-Host "    B3  - 亚光棋盘格双目实拍 + OpenCV 真实内外参标定 (~5分钟)"
    Write-Host "    B4  - 四距离 (0.5/1/2/3m) 实物纸箱 8 帧静态拍摄"
    Write-Host "    B5  - 烧录进阶版片内 D32 Q6 视差重放固件 (dual_uart_v6) + 24B 硬件诊断验收"
    Write-Host ""
    Write-Host "    Q   - 退出菜单"
    Write-Host "======================================================================" -ForegroundColor Cyan
}

while ($true) {
    Show-Menu
    $choice = (Read-Host "请输入编号并回车 (如 B0 / B1 / B2 / B3 / B4 / B5 / Q)").Trim().ToUpper()
    switch ($choice) {
        "A"  { & "$kit\RUN_ALL_A_MARATHON.ps1"; Read-Host "按回车返回菜单" }
        "A1" { & "$kit\05_offline_heavy_runs\run_A1_rtl_full_regression.ps1"; Read-Host "按回车返回菜单" }
        "A2" { & "$kit\05_offline_heavy_runs\run_A2_pds_full_matrix.ps1"; Read-Host "按回车返回菜单" }
        "A3" { & "$kit\05_offline_heavy_runs\run_A3_verilator_720p.ps1" -Frames 3; Read-Host "按回车返回菜单" }
        "A4" { & "$kit\05_offline_heavy_runs\run_A4_blind_400_benchmark.ps1"; Read-Host "按回车返回菜单" }
        "A5" { & "$kit\05_offline_heavy_runs\run_A5_second_unseen_400.ps1"; Read-Host "按回车返回菜单" }
        "A6" { & "$kit\05_offline_heavy_runs\run_A6_algorithm_ablation.ps1"; Read-Host "按回车返回菜单" }
        "A7" { & "$kit\05_offline_heavy_runs\run_A7_board_bitstreams.ps1"; Read-Host "按回车返回菜单" }
        "A8" { & "$kit\05_offline_heavy_runs\run_A8_stress_and_manifest.ps1"; Read-Host "按回车返回菜单" }
        "B0" { & "$kit\CHECK_BOARD_READY.ps1"; Read-Host "按回车返回菜单" }
        "B1" { & "$kit\01_build_and_program\run_build_and_prog.ps1"; Read-Host "按回车返回菜单" }
        "B2" {
            $p = Read-Host "串口号 (直接回车默认 COM9)"; if (-not $p) { $p = "COM9" }
            & "$kit\02_com9_acceptance\run_B2_com9_accept.ps1" -Port $p
            Read-Host "按回车返回菜单"
        }
        "B3" {
            $p = Read-Host "串口号 (回车默认 COM9)"; if (-not $p) { $p = "COM9" }
            $c = Read-Host "棋盘格内角点列数 (回车默认 9)"; if (-not $c) { $c = 9 }
            $r = Read-Host "棋盘格内角点行数 (回车默认 6)"; if (-not $r) { $r = 6 }
            $s = Read-Host "单格边长 mm (回车默认 24.0)"; if (-not $s) { $s = 24.0 }
            & "$kit\03_calibration\run_B3_calib_capture.ps1" -Port $p -Cols ([int]$c) -Rows ([int]$r) -SquareMm ([double]$s)
            Read-Host "按回车返回菜单"
        }
        "B4" {
            $p = Read-Host "串口号 (回车默认 COM9)"; if (-not $p) { $p = "COM9" }
            & "$kit\04_box_measure\run_B4_box_capture.ps1" -Port $p
            Read-Host "按回车返回菜单"
        }
        "B5" {
            $p = Read-Host "串口号 (回车默认 COM9)"; if (-not $p) { $p = "COM9" }
            & "$kit\06_dual_uart_v6_diag\run_B5_dual_uart_v6.ps1" -Port $p
            Read-Host "按回车返回菜单"
        }
        "Q" { break }
        default { Write-Host "无效选项，请重新输入。" -ForegroundColor Red; Start-Sleep -Seconds 1 }
    }
}
