# OmniStereo-PG200 离线大规模验证 & 上板实测总控指南

本文件夹（`D:\FPGA\board_test_kit\`）为你打包了**额度恢复期间可独立跑完的全部机械性大规模验证与开发板实测脚本**。  
所有结果统一保存至 **`D:\FPGA\board_test_kit\results\`**；额度恢复后交给我直接验收即可！

---

## 最省事启动方式：一键中文交互菜单

在 PowerShell 中直接运行：
```powershell
cd D:\FPGA\board_test_kit
powershell -ExecutionPolicy Bypass -File .\START_TEST_MENU.ps1
```
输入 **`A`** 即可无人值守自动跑完所有离线大规模验证（`A5 -> A1 -> A3 -> A4 -> A2`）；也可单独选 `A1`–`A5` 或插上板子选 `B1`–`B4`！

---

## A 组：无需开发板 · 电脑挂机即可跑完的大规模验证（`05_offline_heavy_runs/`）

| 编号 | 一键脚本 | 预计耗时 | 验证内容与产物 |
|---|---|---|---|
| **A5** | `run_A5_clean_sim_out.ps1` | 5 秒 | 安全清理 `.sim_out` 中约 **3.2 GB** 的 PDS 中间二进制（`.vm/.netlist/.db/.adf/.vvp`），**100% 保留所有 `.snr/.ror/.rtr/.log/.sbit`** |
| **A1** | `run_A1_rtl_full_regression.ps1` | ~15 分钟 | 跑完 `tb_prod_chain_v61`（D32+D96 非旁路 `II=1 & II=2` 逐点对拍）+ 1000 帧 `tb_contract_v5` + 全部历史回归 + `01_code` 615 文件 SHA-256 核验 |
| **A3** | `run_A3_verilator_720p.ps1` | ~10 分钟 | Verilator 编译运行真实 **`1280×720 D96 Q6` 非旁路连续双帧**（`II=1` 与 `II=2` 双对比），输出真实周期数与可持续 FPS |
| **A4** | `run_A4_blind_400_benchmark.ps1` | ~35 分钟 | 跑完 **400 场景冻结未见集盲测**（`seed=20261217`，每距离 100 场景，`v61_full` vs `joint_H`），输出逐场景 CSV/JSONL/summary/SHA256 清单 |
| **A2** | `run_A2_pds_full_matrix.ps1` | ~2.5–3 小时 | 串行自动跑完 **6 组 PDS 2025.2 全流程 PnR**（`720p96_full_v6` 三种子 `seed=1/2/3 @ 9.500ns`、`720p96_ii1_v6 @ 10.000ns`、`720p96_board_v6 @ 9.500ns`、`9.090ns` 110MHz 冲刺），每组跑完自动提取 `.snr/.ror/.rtr` 到 `results/A2_pds_matrix/pds_matrix_summary.csv` 并自动清理中间大文件防止爆盘！ |

---

## B 组：需要连接盘古 200 开发板 · 实物上板实测

1. **上电前核查**：双目 OV5640 防插反核对 → 接 JTAG 与 Type-C USB-UART（默认 `COM9`）→ 上电 → 打开 PDS Programmer（端口 `65510`）。
2. 按顺序运行（或通过 `START_TEST_MENU.ps1` 选择 `B1`–`B4`）：
   - **B1** (`01_build_and_program\run_build_and_prog.ps1`)：一键编译并烧录 `dual_ov5640_uart_top`（硬件 180° 正像 + 主从曝光联锁 + I2C 容错）
   - **B2** (`02_com9_acceptance\run_B2_com9_accept.ps1`)：COM9 抓 20 帧校验 CRC16=0 / `flip_hw=1` / `ae_locked=1` / 8 帧噪声 / 亮度差 / 同步偏差
   - **B3** (`03_calibration\run_B3_calib_capture.ps1`)：实拍 15–25 组亚光棋盘格并一键生成真实内外参 `calib_real.json`
   - **B4** (`04_box_measure\run_B4_box_capture.ps1`)：四距离（0.5/1/2/3m）实物纸箱 8 帧静态拍摄 + 卷尺真值记录

---

## 完成后交回验收

所有产物自动归集在 `D:\FPGA\board_test_kit\results\`（核对清单见 [results/ACCEPTANCE_CHECKLIST.md](results/ACCEPTANCE_CHECKLIST.md)）。  
额度恢复后只需对我说：**“测试已跑完，请验收 `board_test_kit/results` 并生成最终报告”**！
