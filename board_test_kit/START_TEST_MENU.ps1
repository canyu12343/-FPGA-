$kit = Split-Path -Parent $MyInvocation.MyCommand.Path

function Show-Menu {
    Clear-Host
    Write-Host "======================================================================" -ForegroundColor Cyan
    Write-Host "   OmniStereo-PG200  独立全量验证 & 上板实测一键启动台 (v6.1)         " -ForegroundColor Cyan
    Write-Host "======================================================================" -ForegroundColor Cyan
    Write-Host ""
    Write-Host "  [A 组 · 无需开发板 · 电脑挂机自动跑的“大规模机械验证”]" -ForegroundColor Yellow
    Write-Host "    A   - 【一键全自动挂机】依次跑完 A5清理 -> A1全量RTL -> A3 720p仿真 -> A4 400场景盲测 -> A2 PDS 6组PnR"
    Write-Host "    A1  - 全量 RTL 回归 (D32+D96 非旁路对拍 + 1000帧合同压测 + 01_code SHA256, ~15分钟)"
    Write-Host "    A2  - PDS 2025.2 6组全流程 PnR (3种子9.5ns + II=1 720p60 + board + 9.09ns, ~2.5小时)"
    Write-Host "    A3  - Verilator 真实 1280x720 D96 Q6 连续双帧吞吐证明 (II=1 & II=2, ~10分钟)"
    Write-Host "    A4  - Python 400场景冻结未见集盲测 (v61_full vs joint_H, ~35分钟)"
    Write-Host "    A5  - 一键安全瘦身 .sim_out (释放 ~3.2GB 中间二进制, 100%保留所有报告)"
    Write-Host ""
    Write-Host "  [B 组 · 需要连接盘古 200 开发板 · 实物上板实测]" -ForegroundColor Green
    Write-Host "    B1  - 编译并烧录最新 v5/v6.1 实时双目正像+曝光联锁固件 (~3分钟)"
    Write-Host "    B2  - COM9 串口实板验收 (CRC/正像/曝光锁/噪声/同步偏差, ~1分钟)"
    Write-Host "    B3  - 亚光棋盘格双目实拍 + OpenCV 真实内外参标定 (~5分钟)"
    Write-Host "    B4  - 四距离 (0.5/1/2/3m) 实物纸箱 8 帧静态拍摄"
    Write-Host ""
    Write-Host "    Q   - 退出菜单"
    Write-Host "======================================================================" -ForegroundColor Cyan
}

while ($true) {
    Show-Menu
    $choice = (Read-Host "请输入编号并回车 (如 A / A1 / B1 / Q)").Trim().ToUpper()
    switch ($choice) {
        "A" {
            Write-Host "`n>>> 启动无人值守全量离线验证流水线 (A5 -> A1 -> A3 -> A4 -> A2)..." -ForegroundColor Yellow
            & "$kit\05_offline_heavy_runs\run_A5_clean_sim_out.ps1"
            & "$kit\05_offline_heavy_runs\run_A1_rtl_full_regression.ps1"
            & "$kit\05_offline_heavy_runs\run_A3_verilator_720p.ps1"
            & "$kit\05_offline_heavy_runs\run_A4_blind_400_benchmark.ps1"
            & "$kit\05_offline_heavy_runs\run_A2_pds_full_matrix.ps1"
            Write-Host "`n>>> 全部离线大任务执行结束！请查看 board_test_kit\results\" -ForegroundColor Green
            Read-Host "按回车返回菜单"
        }
        "A1" { & "$kit\05_offline_heavy_runs\run_A1_rtl_full_regression.ps1"; Read-Host "按回车返回菜单" }
        "A2" { & "$kit\05_offline_heavy_runs\run_A2_pds_full_matrix.ps1"; Read-Host "按回车返回菜单" }
        "A3" { & "$kit\05_offline_heavy_runs\run_A3_verilator_720p.ps1"; Read-Host "按回车返回菜单" }
        "A4" { & "$kit\05_offline_heavy_runs\run_A4_blind_400_benchmark.ps1"; Read-Host "按回车返回菜单" }
        "A5" { & "$kit\05_offline_heavy_runs\run_A5_clean_sim_out.ps1"; Read-Host "按回车返回菜单" }
        "B1" { & "$kit\01_build_and_program\run_build_and_prog.ps1"; Read-Host "按回车返回菜单" }
        "B2" {
            $p = Read-Host "串口号 (直接回车默认 COM9)"
            if (-not $p) { $p = "COM9" }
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
        "Q" { break }
        default { Write-Host "无效选项，请重新输入。" -ForegroundColor Red; Start-Sleep -Seconds 1 }
    }
}
