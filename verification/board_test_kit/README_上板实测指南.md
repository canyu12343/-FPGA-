# OmniStereo-PG200 离线大规模验证 & 上板实测总控指南

本目录收录早期 A 组离线实验与 B 组上板实测的操作指南。请先看[当前验收入口](README.md)，再按需选用下列脚本。

早期实验的默认结果目录为 `D:\FPGA\verification\board_test_kit\results\`，分版本脚本以实际输出路径为准。

---

## 一键无人值守启动 A 组全量马拉松（推荐！约 8–12 小时全自动跑完）

直接复制运行这一行，挂机即可，随时可打开 `D:\FPGA\verification\board_test_kit\results\MARATHON_STATUS.md` 查看实时进度：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File "D:\FPGA\verification\board_test_kit\RUN_ALL_A_MARATHON.ps1"
```

如需单独选跑某一项（或运行 B 组上板实测），启动交互菜单：
```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File "D:\FPGA\verification\board_test_kit\START_TEST_MENU.ps1"
```

---

## A 组 8 阶段完整实验清单（`05_offline_heavy_runs/`）

| 阶段 | 一键脚本 | 预计耗时 | 核心验证内容与交付产物 |
|---|---|---|---|
| **A1** | `run_A1_rtl_full_regression.ps1` | ~15 分钟 | D32+D96 非旁路 `II=1 & II=2` 逐点对拍 + 1000 帧 `tb_contract_v5` + 全量历史回归 + `01_code` 615 文件 SHA-256 |
| **A3** | `run_A3_verilator_720p.ps1` | ~15 分钟 | Verilator 真实 **`1280×720 D96 Q6` 非旁路连续 3 帧（276 万像素）**吞吐证明（`II=1` & `II=2` 双对照） |
| **A6** | `run_A6_algorithm_ablation.ps1` | ~45 分钟 | **8 组答辩级算法消融表**：VGA/960×540/720p、Q4 vs Q6、ZNCC11 开关、v5 vs joint_H vs v61、**单帧 vs 8 帧静态融合** |
| **A7** | `run_A7_board_bitstreams.ps1` | ~15 分钟 | 预编译两版盘古 200 板卡 `.sbit` 固件（`dual_ov5640_uart_top` 实时流版 + `dual_uart_v6` 片内 D32 Q6 重放版） |
| **A4** | `run_A4_blind_400_benchmark.ps1` | ~75 分钟 | **400 场景冻结未见集盲测 #1**（`seed=20261217`，`v61_full` vs `joint_H` vs `v5_baseline` 同场对比） |
| **A5** | `run_A5_second_unseen_400.ps1` | ~75 分钟 | **400 场景独立泛化盲测 #2**（`seed=20261219`）+ **200 场景强标定扰动压力测**（`dy=±0.20px, d_cx=±1.50px`） |
| **A2** | `run_A2_pds_full_matrix.ps1` | ~5–6 小时 | **10 组 PDS 2025.2 全流程 PnR 矩阵**：3 种子 `9.5ns` + 2 种子 `9.09ns`(110MHz) + `8.70ns`(115MHz) + 3 组 `II=1` 720p60 + `board` 顶层 |
| **A8** | `run_A8_stress_and_manifest.ps1` | ~1 分钟 | 校验 `01_code` 615 文件完整性并生成全部产物的 `RESULTS_MANIFEST.json` 封箱清单 |

---

## B 组：盘古 200 上板实测（插板后通过 `START_TEST_MENU.ps1` 选 `B1–B4`）

- **B1** (`01_build_and_program\run_build_and_prog.ps1`)：一键烧录正像 + 曝光联锁双目固件（若已跑完 `A7`，免编译直接秒烧！）
- **B2** (`02_com9_acceptance\run_B2_com9_accept.ps1`)：COM9 抓 20 帧基础体检（CRC/正像/曝光锁/噪声/亮度差/同步偏差）
- **B3** (`03_calibration\run_B3_calib_capture.ps1`)：亚光棋盘格双目实拍（**宿舍桌面 35cm–70cm 内多倾斜角度即可**，共 15–25 组）+ OpenCV 计算真实 `fx/fy/cx/cy/B/d_cx`
- **B4** (`04_box_measure\run_B4_box_capture.ps1`)：实物纸箱 8 帧静态拍摄 + 卷尺真值记录（**宿舍空间有限时先拍 50cm 左右 3–4 组就足够：** 正放 50cm 正常光 / 斜放 35°~60° 50cm 正常光 / 50cm 关灯弱光 / 可选桌面最远 ~65cm；**2m/3m 后续去走廊或实验室再补拍**）
