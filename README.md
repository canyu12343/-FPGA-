# OmniStereo-PG200 — 双目立体视觉与三维实时测量系统

## 当前入口 · 2026-12-25

- **离线演示**　[Open_Corridor_Review.cmd](Open_Corridor_Review.cmd) 打开经过校验的走廊开发组。本机需有原始记录。公开仓库不含实拍、尺量表或本地报告图片。
- **上板工作站**　[Open_Contest_Studio.cmd](Open_Contest_Studio.cmd) 使用千兆网接收。独立副屏接 FPGA 的 HDMI OUT。旧版入口与硬件配置见下文。
- **工程验收**　[上一版工作站基线](docs/V18_STATION_REVIEW.md)和[本轮目标与目录](docs/V19_PROGRESS.md)。预览帧、原生深度帧和三边测量次数分别统计。
- **采集协作**　[同一套双摄换电脑](teammate_field_kit/README.md)。OSV8 双目 VGA 原图走 UDP 52008，OSC9 整机调试走 52010。不要把正式采集和盲测放进版本库。

### 已有工具与资料

本机实物演示用 [Open_Metric_Station.cmd](Open_Metric_Station.cmd)。先看[现场操作与已验证范围](docs/reports/studio/V11_BOARD_AND_MEASUREMENT.md)、[整机启动与标定](docs/V11_LIVE_CHAIN.md)及[赛题与精度选型](docs/reports/measurement/V11_CONTEST_ACCURACY.md)。演示需本机已校验的 SRAM 程序及接收配置。

固定工作台可按[自动换箱与尺寸测量](docs/reports/motion/V11_AUTOMATIC_DESK.md)操作。更换电脑或网卡见[同机 E97 源码重建](docs/V11_SAME_CAMERA_BUILD.md)。现场实物与开发回放分开统计。

历史进展见 [V10 纸箱定位与建模](docs/reports/geometry/V10_BOX_RECONSTRUCTION.md)、[内核和算法对照](docs/reports/geometry/V10_CORE_AND_GEOMETRY.md)、[真机传输记录](docs/reports/board/V10_WIRED_BRINGUP.md)、[V9 交接单](docs/reports/design/OMNISTEREO_V9_HANDOFF.md)与[千兆网整机时序](docs/V9_BOARD_GBE.md)。合成结果和实物精度分开记录。原始数据、盲测与本机 PDS 目录留在队内。

第十一届全国大学生集成电路创新创业大赛（集创赛）· 紫光同创杯 · 方向一  
目标平台：**紫光同创盘古 200（PG2L200H-6 FBB676）+ 双目 OV5640 + PC 三维计量工作站**

---

## 目录结构导航

| 目录 | 定位与职责 | 修改边界 |
|---|---|---|
| `board_test_kit/` | **【独立上板实测套件】** 一键编译烧录、COM9 串口验收、双目标定拍摄、四距离实物拍摄脚本与结果目录 | 上板实测主入口 |
| `fpga_core/` | 纯 Verilog-2001 核心算法 IP（Remap、AD-Census、5 路径 SGM、ZNCC11 Q6、平面扣桌、CCL 3D 定位） | 成员 B |
| `fpga_sys/` | 系统级流水线顶层（`stereo_vision_top`、`remap_scheduler_v6`、`rect_join_v6`、避障、UDP、HDMI HUD）与仿真 TB | 成员 A |
| `pds_championship/` | PDS 2025.2 全流程综合/布局布线/多角时序验证脚本（720p D96 Q6 已达 **109.29 MHz Post-PnR**） | 硅片时序收敛 |
| `pds_board_vga64/` | 开发板级 RTL 与约束（含 `live_uart_dual` COM9 实时双目传图与 `stereo_board_v6`） | 板级联调 |
| `sim_python/` | Python 定点黄金模型、RTL 向量生成器、冻结未见盲测基准套件 | 成员 C |
| `host_pc/` | PC 上位机：高精度三维计量（`metrology_v5/v6/v61`）、WebGL2 双屏指挥中心、串口/UDP 接收验收工具 | 成员 C |
| `docs/` | 项目目标/计划、架构评审报告、v4/v5/v6/v6.1 实测证据与进度日志（当前断点见 `docs/V61_PROGRESS.md`） | 项目基准文档 |
| `01_code/` | 原始交接参考基线工程（615 个文件） | **严格只读保护** |
| `04_硬件资料/` | 盘古 200 硬件手册（`MES2L676-200HP`）与 OV5640 数据手册 | 只读参考 |
| `05_厂家参考/` | 紫光同创官方参考例程 | 只读参考 |
| `02_归档/` & `03_输出/` | 历史归档文件与早期演示输出 | 归档备份 |

---

## 历史里程碑（2026-12-17）

- **PDS 2025.2 真实 Post-PnR（`720p96_full_v6`, seed=2, 9.500 ns）**：
  - Slow Setup **`WNS = +0.350 ns`（`TNS = 0`）**，实测 Post-PnR **Fmax = 109.29 MHz**
  - Slow/Fast Hold、MPW 全部零违例；`Adm-4096 = 0`；`LUT = 49.99%`、`DRM(grid) = 75.18%`、`APM = 58.38%`、`LUTM = 0`
- **真实 D96 非旁路生产链（`II=1`, `USE_REMAP_SCHED=1`, `cfg_bypass_remap=0`）**：`3456/3456` 像素逐点 0 误差通过
- **离线板级 `dual_uart_v6` + `dvp_down4_fb_v61`**：双目采集 + 原子冻结 + D32 Q6 重放 + 24B CRC16 全链路 `ALL_PASS`
- **下阶段恢复入口**：详见 [docs/V61_PROGRESS.md](docs/reports/design/V61_PROGRESS.md)；上板实测请直接进入 [board_test_kit/README_上板实测指南.md](board_test_kit/README_上板实测指南.md)
