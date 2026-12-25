# PG2L200H 双目立体视觉与三维实时测量系统 — 深度技术交接与架构优化评审书（面向 Claude 架构师）

- **文档目的：** 为下一阶段接入 **Claude** 进行深度架构审查、底层硅片优化、真板工程合体与冲冠方案制定，提供一份**100% 忠实于当前代码库、零粉饰、精确到模块/位宽/管脚/实测数据/已知短板**的全景技术档案。
- **生成时间：** 2026-12-16
- **工作区根目录：** `D:\FPGA`
- **参赛赛道：** 第十一届全国大学生集成电路创新创业大赛（集创赛）· 紫光同创杯 · 方向一《具身智能的“眼睛”——双目立体视觉与三维实时测量系统》
- **当前总架构代号：** **Arch 5 · `OmniStereo-PG200`**（已完成 Python 黄金模型、12 工况离线基准、39 文件 Verilog-2001 RTL、13/13 `iverilog` 0-error 仿真、100% 离线 WebGL2 指挥舱浏览器 QA；**尚未执行 `pds_shell.exe` 综合布局布线及新核真板合体**）

---

## 1. 竞赛目标、100 分评分对标与不可逾越的红线

### 1.1 赛题 100 分对标与双档指标（摘自 [PROJECT_GOALS.md](../../PROJECT_GOALS.md)）

| 赛题模块（100 分） | 分值 | 赛题最低要求 | 阶段一：保底通车目标 | 阶段二：冲冠满血目标（本项目主攻） | 当前状态 |
|---|---:|---|---|---|---|
| **1. 双目同步采集** | **6 分** | $\ge 640\times480@30\text{fps}$，偏差 $\le 1$ 行 | $640\times480@30\text{fps}$，偏差 $\le 1$ 行 | **$1280\times720@30\text{fps}$**（兼 $640\times480@60\text{fps}$），**严格 0 行偏差** + OSD | `01_code` 已真板采图但有 `sync_err` 漂移；新 `stereo_sync_align.v` 已仿真通过，待真板接入 |
| **2. 标定与极线校正** | **8 分** | 硬件实时极线校正 + 量化竖直残差 | 亚光棋盘格标定 + 双线性 Remap | 重投影与竖直残差 **$< 0.25\text{ px}$** + **千兆网 `0x10` 在线热更新压缩 LUT（免重综合）** | 仿真闭环通过（竖直残差 `0.151 px`，LUT->Remap `2048/2048 0-err`）；真机棋盘格未实拍 |
| **3. 实时立体匹配与深度图** | **10 分** | FPGA 实时输出稠密深度图 | 64 级视差 + 5×5 Census + Box | **128 级视差 + 5-Tap 十字均值 7×7 AD-Census + 双向 5 路径 7b SGM + 等角 1/16 亚像素 + LRC + 1-2-1 修剪中值 + 边缘引导补洞** | **`OmniStereo-PG200` RTL 已 `1536/1536 0-err` 仿真通过**；待 PDS 综合与真板上板 |
| **4. 深度读出与上位机联动** | **6 分** | 上位机显示深度图及像素级测距 | UDP 上传左图+16b深度 + 点击测距 | GigE UDP 同步上传 + **HDMI 四分屏本地热备份** + 任意像素 (X,Y,Z) + 多伪彩切换 | WebGL2 上位机与零除法器 HDMI HUD RTL 均已闭环；缺少真板 RGMII MAC 与 MS7210 驱动 |
| **5. 三维尺寸实时测量** | **14 分** | 0.5m～3m 误差尽可能小 | 0.5m～2m 规则物体 $< 5\%$ | **0.5m $<1\%$ / 1m $<1.5\%$ / 2m $<2\%$ / 3m $<3\%$**；RANSAC 扣桌面 + PCA 任意角 L/W/H + 异形体积积分 | **12 工况仿真 `12/12 PASS`（均值 0.49%~1.40%）**；待真机实拍验证 |
| **6. 3D 定位与硬实时避障** | **16 分** | 实时 3D 定位 + 硬件避障 $\le 50\text{ ms}$ | 基础深度阈值 LED 预警 | FPGA 纯硬件 RGB-D+CCL **TOP-4 3D 定位（$<5\text{ ms}$，实仿 `4.88 us`）** + **5 扇区抗噪避障（$<2\text{ ms}$）** + 变频蜂鸣器 + 机械臂 `$PICK` 帧 | RTL 仿真全过；需硬件实测 Inserter 波形 & 分配外接蜂鸣器管脚 |
| **7. 3D 点云可视化** | **10 分** | PC 端实时彩色 3D 点云交互 | $\ge 15\text{ fps}$ 基础点云 | **$\ge 30\text{ fps}$ 稠密彩色 3D 点云** + OBB/机械臂/3D 卡尺叠加 | **WebGL2 实测 `18,000 PTS @ 60~144 FPS`**，0 Console 错 |
| **8. 创新场景、工程规范与答辩** | **30 分** | 应用演示 + 规范源码 + 报告答辩 | 单场景演示 + 基础文档 | **“智慧物流异形包裹体积精测 + 机械臂抓取引导 / 具身避障”**双模式 + 完整 PDS 资源/$F_{\max}$/功耗报告 | 指挥舱双模式与报告骨架齐备；待 PDS 实测报告与真机 3 分钟一镜到底视频 |

### 1.2 绝对不可逾越的工程与赛题红线
1. **官方传感器锁定：** 必须使用官方推荐 `Double_OV5640` 双目模组，严禁私换第三方深度相机或 USB 双目。
2. **纯 FPGA 硬件算力：** 严禁外挂 RK3568 等协处理器跑立体匹配；核心采集、校正、立体匹配、避障、3D 定位必须在 `PG2L200H` 纯硬件流水线实时完成。
3. **保护已验证的真板基线：** **`D:\FPGA\01_code\` 目录已真板烧录验证通过（`PASS=33, FAIL=0`, `0/4800` overflow），严禁直接破坏性修改 `01_code`！** 若基于其壳体集成新核心，应复制出独立新工程目录。
4. **Verilog 编码铁律：** 纯 Verilog-2001（`-g2001`）、单时钟域（仅 CDC 边界用异步 FIFO）、同步低有效复位 `rst_n`、**可综合 RTL 严禁行为级 `/` `%`**、**严禁 2D 解包 BRAM 数组**（防止紫光 PDS `Sdm-2010` 冲突）、全量 `Self-Checking Testbench` 与 Python 定点黄金 `.hex` 对拍 `0 error`。
5. **硬件防烧毁红线：** `Double_OV5640` 接 `MES-FMC-LPC-IO` 子卡 **`J2`** 时，背面白色 `1/2` 标记必须对齐 `J2-1`（防 `J2-2` +5V 倒灌 3.3V）；底板跳线 **`J20=2V5`**（对应 `LVCMOS25`）；严禁带电插拔。
6. **量化举证原则：** 禁止任何编造数据；当前仿真数据与未来真机实测数据必须清晰区分。

---

## 2. 物理硬件平台、已核实管脚与本机工具链现状

### 2.1 硬件器件与资源上限
- **开发板：** 紫光同创盘古 200Pro+（`MES2L676-200HP`）+ `MES-FMC-LPC-IO V1.1` 子卡 + `Double_OV5640` 双目模组
- **主芯片：** `PG2L200H-6IFBB676`（Logos2 系列）
  - **LUT6：** `159,800`
  - **FF：** `319,600`
  - **36K BRAM：** **`415` 块**（`14,940 Kbit`）
  - **APM (25×18 乘法器)：** **`740` 个**
  - **片外 DDR3：** 双片 16-bit 组 32-bit 位宽，总容量 `8 Gbit = 1 GB`（`125 MHz` 差分参考时钟 `N3/N2`）
- **当前物理配件状态：**
  - **已有并连板验证：** 盘古 200Pro+ 开发板、`Double_OV5640` 双目模组、JTAG 下载器、USB-UART (`COM9 @ 115200`)。
  - **暂缺/待采购到位：** HDMI 线、千兆网线、刚性锁死双目支架、亚光棋盘格标定板、外接有源/无源蜂鸣器。

### 2.2 已核实的真实板卡管脚（源自 `01_code/pds/sCPU.fdc` 与硬件手册）
- **基础时钟/复位/调试：** `clk = D18`（27MHz/50MHz 晶振，按手册核对 `clk_27m=D18`），`KEY0..4 = C22, C23, B22, A22, B20`（`rstn=C22`），`LED0..7 = A20, C18, C19, E18, A17, A18, C17, B17`，`UART TX/RX = C24 / B24`（`LVCMOS33`）。
- **双目 OV5640（FMC `J2`，`J20=2V5`，`LVCMOS25`）：**
  - 两颗摄像头共用模组板载 `U27 24.00MHz XCLK`（同源无频差！）；
  - 双路 I2C 完全物理独立（`bus1: W21/U14`, `bus2: W19/V16`），无 `0x78` 从机地址冲突，且可独立写 VTS 寄存器 (`0x380E/0x380F`) 做 0 行锁相！
- **板载 HDMI TX（`MS7210`）与千兆网 PHY（`RTL8211F`）：** 硬件手册已核实引脚；**重要风险点：** `MS7210` 与 `RTL8211F` 共用 `RSTN_OUT = G25`，复位时序必须协同避免互相拉死。

### 2.3 已在真板上跑通的基线事实（`D:\FPGA\01_code`）
`01_code` 为前期交接的 RISC-V 软核 + 视觉前端工程，已在本机 PDS 2025.2 编译烧录并经 `COM9` 实测抓包确认：
- **SCCB 双摄识别：** `bus1=ACK bus2=ACK id1=0x00005640 id2=0x00005640 cfg errs=0/0`
- **双目 DVP 采集：** 连续采集 `lines=480, pixels=307200`（640×480），DDR3 校准 `init=1`，4 读写自检 PASS
- **旧版玩具匹配器实测：** `PASS=33 FAIL=0`，`disparity 5 -> 16/16 correct`，缩略图视差溢出 `0/4800`
- **真板暴露的两个已知局限：**
  1. `cam1 - cam2` 帧差约 3 帧且 `sync_err` 每帧递增（因尚未写入 VTS 自动锁相逻辑）；
  2. `01_code` 的 `match_engine.v` 仅为极简 32 级整像素匹配器，且通过 115200 串口开机 dump 一次 `80×60` 缩略图，无法满足赛题高帧率、高分辨率与高精度要求。

### 2.4 本机软件与仿真工具链
- **紫光 PDS 2025.2：** `D:\PDS_2025.2\PDS_2025.2-ads\bin\pds_shell.exe`（综合实现）与 `cdt_cfg.exe`（JTAG 烧录，端口 `127.0.0.1:65510`）。
  - *已核实的 PDS 2025.2 精确 Tcl 语法：* `create_project ... -project_type rtl -force -syn_tool ads -in_process` -> `set_arch -family Logos2 -device PG2L200H -speedgrade -6 -package FBB676` -> `add_design` -> `add_constraint` -> `compile -top_module ...` -> `synthesize -ads -fanout_guide 32` -> `dev_map` -> `place -gplace_seed 2` -> `route` -> `route_optimize` -> `report_timing` -> `report_power` -> `gen_netlist` -> `gen_bit_stream`。
- **Icarus Verilog 仿真：** `D:\cerc01\oss-cad-suite\bin\iverilog.exe` + `vvp.exe`（注意必须将 `PATH` 前置 `D:\cerc01\oss-cad-suite\bin;D:\cerc01\oss-cad-suite\lib;` 并将 `TEMP/TMP/TMPDIR` 指向 `D:\FPGA\.sim_out`，规避 Windows 临时目录权限问题）。
- **Python 环境：** 已装 `numpy`、`scipy`、`cv2`（headless 无 GUI 窗口）、`PIL`、`matplotlib`、`aiohttp`、`flask`、`tornado`、`PyQt5`、`OpenGL`、`tkinter`；未装 `fastapi/uvicorn/websockets/open3d/pyserial`。

---

## 3. 代码库全景目录与三大系统接口契约

### 3.1 目录与核心资产清单（精确到文件与行数）

| 目录 | 定位与职责 | 核心文件清单（行数） |
|---|---|---|
| `01_code/` | **只读保护**：已真板验证的 OV5640+DDR3+UART 交接基线 | `vsrc/dvp_rx.v`, `i2c_master.v`, `ddr3_ip/` (74 文件), `ddr3_axi_master.v`, `frame_grab.v`, `pds/build_local.tcl`, `pds/sCPU.fdc` |
| `hardware/fpga_core/` | 成员 B：核心视觉算法 RTL（纯 Verilog-2001，全 1D BRAM，零除法器） | **现役 Arch 5 (`OmniStereo`)**: `ad_census7_omni.v` (308), `sgm_5path_omni.v` (396), `subpixel_lrc_med_omni.v` (531), `hole_fill_guided.v` (251), `tb_omnistereo_pg200.v` (157)<br>**校正与定位**: `grid_lut_interp.v` (191), `remap_bilinear.v` (193), `ccl_3d_locator.v` (391)<br>**历史演进对比留档**: `census5_box_64.v` (362), `*_opt.v` (Arch 2), `*_hyper.v` (Arch 4) 及对应全部 TB |
| `hardware/fpga_sys/` | 成员 A：系统级 SoC、同步、避障、UDP、HDMI HUD | `stereo_vision_top.v` (366), `stereo_sync_align.v` (137), `obstacle_5sector.v` (215), `hdmi_hud_quad.v` (355), `turbo_cmap_lut.v` (38), `udp_packet_framer.v` (264), `udp_ipg_pacer.v` (34), `crc16_ccitt.v` (42) 及 5 套 TB |
| `verification/sim_python/` | Python 定点黄金模型、标定、消融与 12 工况压测 | `stereo_golden.py` (1106), `arch_exploration.py` (636), `calib_and_lut.py` (413), `contest_benchmark.py` (322), `udp_loopback_sim.py` (354), `lint_verilog.py` (152), `vectors/*.hex` |
| `software/host_pc/` | PC 端 3D 计量引擎与旗舰级 100% 离线 WebGL2 指挥舱 | `workstation_3d.py` (719), `command_center_server.py` (602), `command_center/static/{index.html,style.css,webgl_cloud.js,app.js}` (1950 行), `uart_viewer.py` (136), `uart_live_viewer.py` (405) |
| `hardware/pds_championship/` | 11 模块 `OmniStereo-PG200` SoC 的 PDS 2025.2 综合评估工程 | `build_championship.tcl` (40), `championship_synth_wrap.v` (132), `championship_synth.fdc` (74) |
| `docs/` | 权威基准、消融图、12 工况报表与预览图 | `PROJECT_GOALS.md`, `PROJECT_PLAN.md`, `BENCHMARK_REPORT.md`, `FPGA_OPTIMIZATION_GUIDE.md`, `arch_ablation_chart.png`, `benchmark_charts.png`, `sim_hdmi_hud_preview.png`, `command_center_preview.png` |
| 根目录 | 一键回归/综合脚本 | `run_morning.ps1` (148 行，AST 0 错误) |

### 3.2 三大冻结接口契约
- **契约 1（片内视频流）：** 统一单时钟域 `clk`（目标 `100~150 MHz`）、同步低复位 `rst_n`、握手信号 `valid / sof / eol / data`；输出视差统一为 **16-bit 无符号定点 `U7.4`**（高 12 位整数 + 低 4 位 `1/16` 亚像素，即 `disp_px = disp_q4 / 16.0`），无效/遮挡点统一编码为 **`16'hFFFF`**。
- **契约 2（DDR3 分区规划）：** 双 16-bit 32-bit 总线 1 GB DDR3 划分为 `Left_Raw`（双缓冲）、`Right_Raw`（双缓冲）、`Remap_LUT`、`Depth_Frame`（双缓冲）。
- **契约 3（千兆网 UDP 双向协议）：** 帧头 `MAGIC = 0x55AA`（2B）+ `MSG_TYPE`（1B：`0x01` 左图 / `0x04` 16b 深度行 / `0x05` 3D 定位与避障状态 / `0x10` PC 下发压缩 LUT 切片 / `0x90` FPGA 热更新确认 ACK）+ `FRAME_ID`（1B）+ `ROW_ID`（2B）+ `PAYLOAD_LEN`（2B）+ `PAYLOAD` + 帧尾 **`CRC-16/CCITT-FALSE`**（2B，多项式 `0x1021`，初值 `0xFFFF`）。

---

## 4. 核心算法与硅片级 RTL 架构深潜（`OmniStereo-PG200`）

### 4.1 端到端硬件数据流（[stereo_vision_top.v](../../../hardware/fpga_sys/stereo_vision_top.v)）

```text
cam1/2_vsync,href ──► [1] stereo_sync_align ──► VTS_ADJ (0x380E/0x380F) + sync_err/fps
UDP RX (0x10 LUT) ──► [11] udp_packet_framer (CRC16 + 0x90 ACK) ──► 8B Deserializer (0-div)
                                                                           │
cam_left/right_raw ─► [2] grid_lut_interp x2 (4-Bank BRAM, Q12.4) ─► [3] remap_bilinear x2
                                                                           │ (st_in_l/r, 1 px/clk)
  ┌────────────────────────────────────────────────────────────────────────┘
  ▼
[4] ad_census7_omni      : 12×1D BRAM | 5-Tap Cross-Mean 7x7 Census + Zero-BRAM Sobel + AD ──► 6-bit cost[DMAX*6-1:0]
  │
  ▼
[5] sgm_5path_omni       : 双向 5 路径 (0°+180°+45°+90°+135°) 7b SGM + 预存 7b 行最小边车 BRAM
                           + 1 行乒乓 1D BRAM 180° 反向回扫 ──► 10-bit S_total[DMAX*10-1:0] (稳态 1 px/clk, 2 行延迟)
  │
  ▼
[6] subpixel_lrc_med_omni: 10b 平衡树 WTA + 非邻域独特性 (UNIQ_MARGIN=4) + 无除法等角 1/16 亚像素
                           + 零开销反向 LRC (LRC_THRESH=1) + 5 级流水 5x5 1-2-1 修剪中值 ──► U7.4 disp_q4
  │
  ▼
[7] hole_fill_guided     : 1 行双乒乓 1D BRAM 背景优先边缘引导补洞 (LUMA_MARGIN=8) ──► 100% 稠密 U7.4 深度流
  │
  ├───────────────────────────────┬───────────────────────────────┐
  ▼                               ▼                               ▼
[8] ccl_3d_locator            [9] obstacle_5sector           [10] hdmi_hud_quad
  TOP-4 单遍 CCL + 32cyc 除法器    5 扇区抗噪直方图                零除法器 2^N OSD + Double-Dabble BCD
  + 0.75/0.25 IIR (4.88 us)       + 变频蜂鸣 PWM + $PICK ASCII    + 战术四角框 + 0-ROM Turbo 色标尺
```

### 4.2 `OmniStereo-PG200` 逐级数学与微架构精确定义

1. **Stage 1 · [ad_census7_omni.v](../../../hardware/fpga_core/ad_census7_omni.v)（严格对齐 `stereo_golden.py::ad_census7_omni_cost6`）：**
   - 7×7 窗口使用 12 条独立 1D BRAM 行存（左 6 条 + 右 6 条，消除 2D 数组 `Sdm-2010`）。
   - **5-Tap 十字均值参考 Census：** `ref = (4*I(0,0) + I(-1,0) + I(+1,0) + I(0,-1) + I(0,+1) + 4) >> 3`，其余 48 邻域与 `ref` 比较生成 48-bit 串；2 级平衡 Popcount48 树求 Hamming 距离 `ham ∈ [0..48]`。
   - **零 BRAM 水平 Sobel 梯度：** 直接取 7×7 窗口中央行左右邻差 `gx = I(0,+1) - I(0,-1)`，求梯度绝对差 `gd = |gx_L - gx_R|`。
   - **6-bit 融合代价：** `cost6 = min(62, (ham >> 1) + (ad >> 3) + (gd >> 3))`（动态范围 `0..62`）。
2. **Stage 2 · [sgm_5path_omni.v](../../../hardware/fpga_core/sgm_5path_omni.v)（严格对齐 `stereo_golden.py::sgm_5path_omni_7bit_fixed`）：**
   - 参数：`PW = 7`（单路径饱和上限 `127`），`P1 = 8`，`P2_BASE = 44`，`P2_MIN = 12`；边缘自适应 `P2_eff = max(P2_MIN, P2_BASE - |I_cur - I_prev|)`。
   - **预存行最小边车 BRAM：** 跨行写回 `UL (45°)`、`U (90°)`、`UR (135°)` 7-bit 代价向量时，顺手把 7-bit 行最小值写入独立边车 BRAM (`ul_min_row/u_min_row/ur_min_row`)，彻底消除读出口的 3 棵 128 路比较树！
   - **双向 5 路径对称回扫：** 4 条正向路径（`0°/45°/90°/135°`）求和 `S4 ∈ [0..408]` 写入 1 行乒乓 1D BRAM（同时缓存该行 6-bit `cost` 与 8-bit `luma`）；下一行到达时一边写 Bank A，一边从右向左逆序读 Bank B 计算第 5 路径 `180°`（`L_r ∈ [0..127]`），叠加成 **10-bit `S_total = S4 + L_r ∈ [0..535]`**，再经输出反转乒乓 1D BRAM 按正序 `x=0..W-1` 吐出。延迟仅 **2 行**（`~12.8 us @ VGA 100MHz`），稳态吞吐 **`1 pixel/clock`**。
3. **Stage 3 · [subpixel_lrc_med_omni.v](../../../hardware/fpga_core/subpixel_lrc_med_omni.v)（严格对齐 `stereo_golden.py::subpixel_equiangular_lrc_trim_fixed`）：**
   - **10-bit 平衡树 WTA + 非相邻独特性：** 求全局最小 `c0 = S[d0]` 及非相邻次小 `c2 = min_{|d-d0|>=2} S[d]`，要求 `c2 - c0 >= UNIQ_MARGIN (4)`。
   - **无除法等角（Equiangular）1/16 亚像素插值：** 针对 `cm = S[d0-1], c0 = S[d0], cp = S[d0+1]`，采用等角分母 `den = 2 * (max(cm, cp) - c0)`，通过 8 路并行移位比较器（`num*16` 对比 `k*den`）实现零除法 1/16 亚像素偏移 `delta ∈ [-8..+8]`，彻底消除抛物线拟合的像素锁死偏差。
   - **零开销反向 LRC：** 复用左目 `S_total` 矩阵在对角线 `(x_L, d)` 处向右侧维护 `DMAX` 深度最小代价槽，零额外 SGM 计算开销实现 `|d_L - d_R| <= 1` 左右一致性校验。
   - **5 级流水 `5×5 1-2-1` 修剪中值滤波：** 对窗口内有效点排序，取中位三点 `(m[-1] + 2*m[0] + m[+1] + 2) >> 2`，既去椒盐又保斜坡亚像素连续性。
4. **Stage 4 · [hole_fill_guided.v](../../../hardware/fpga_core/hole_fill_guided.v)：**
   - 单行双乒乓 1D BRAM 正反扫记录左右最近有效视差及对应亮度 `(dL, lL)`、`(dR, lR)`；优先选择与当前空洞像素亮度更接近一侧（`LUMA_MARGIN=8`），亮度相近时强制取**背景更远（较小视差）**一侧，防止前景物体向背景产生 Halo 拖尾；全图有效率 100%。

### 4.3 已实现的系统外设与上位机能力
- **硬件 3D 定位（[ccl_3d_locator.v](../../../hardware/fpga_core/ccl_3d_locator.v)）：** 单遍连通域 + TOP-4 多目标排序 + 32 周期时分移位减法除法器（无 `/`）+ 0.75/0.25 IIR 帧间防抖；仿真端到端延时 `488 cycles = 4.88 us @ 100 MHz`（远优于 5 ms 指标）。
- **硬件 5 扇区避障（[obstacle_5sector.v](../../../hardware/fpga_sys/obstacle_5sector.v)）：** 5 扇区最小命中数抗噪直方图 + 红黄绿 LED + 倒车雷达变频蜂鸣 PWM + UART2 机械臂 `$PICK,A=...,D=...` ASCII 帧；末行后数拍输出（`< 1 us`）。
- **零除法器 HDMI HUD（[hdmi_hud_quad.v](../../../hardware/fpga_sys/hdmi_hud_quad.v)）：** 四分屏（Q0 左图+战术四角框 `[ ]` / Q1 右图+5 扇区透视 / Q2 256 色 Turbo+零额外 ROM 右侧色标尺 / Q3 Double-Dabble BCD 点阵遥测仪表），全模块零 `/`、`%` 除法器，720P 自动 2× 高清字库缩放。
- **PC 端 3D 测量与 WebGL2 指挥舱（[workstation_3d.py](../../../software/host_pc/workstation_3d.py) + [command_center_server.py](../../../software/host_pc/command_center_server.py)）：**
  - MSAC RANSAC 桌面拟合 + 轻度双边深度平滑 + `h >= 0.74*H` 顶面 `2×2` 开运算核心 2D 惯量矩 PCA（`sqrt(12*λ) - 0.38*gs` 修正边缘缩水）+ 异形件栅格高度积分体积。
  - 100% 离线 `aiohttp` + 原生 WebGL2 GLSL 指挥舱：18,000 点 `60~144 FPS`、GPU 高度剖面切片、2-Link IK 3D 具身机械臂 + 随 `yaw_deg` 旋转双指夹爪、2D/3D 联动两点激光毫米卡尺、`/api/omni_solve` 现场真算法解算模式、一键 `0x10` 在线重标定台。

---

## 5. 量化成果与严格验证状态矩阵（实事求是区分“已验证”与“未验证”）

### 5.1 12 组全工况压测明细（[BENCHMARK_REPORT.md](../../BENCHMARK_REPORT.md)，等效光学 `fx=800px, b=80mm, DMAX=128`）

| 距离 | 光照 | 视差 MAE | L 误差 | W 误差 | H 误差 | 三维均值 | 冲冠红线 | 体积误差 | 结论 |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---|
| 0.5 m | 正常 / 强光 / 暗光 | 0.129 / 0.128 / 0.139 | 1.04 / 0.79 / 1.26% | 0.49 / 0.48 / 0.64% | 0.20 / 0.19 / 0.36% | **0.58 / 0.49 / 0.75%** | < 1.0% | 1.35 / 1.17 / 0.17% | **3/3 PASS** |
| 1.0 m | 正常 / 强光 / 暗光 | 0.100 / 0.099 / 0.119 | 1.33 / 1.85 / 0.25% | 1.45 / 1.59 / 1.75% | 0.31 / 0.31 / 0.51% | **1.03 / 1.25 / 0.84%** | < 1.5% | 0.57 / 0.05 / 2.12% | **3/3 PASS** |
| 2.0 m | 正常 / 强光 / 暗光 | 0.091 / 0.090 / 0.107 | 0.62 / 0.61 / 0.28% | 0.90 / 0.17 / 0.93% | 1.26 / 1.13 / 0.78% | **0.93 / 0.64 / 0.66%** | < 2.0% | 0.30 / 0.53 / 0.04% | **3/3 PASS** |
| 3.0 m | 正常 / 强光 / 暗光 | 0.093 / 0.092 / 0.103 | 1.10 / 1.51 / 1.19% | 2.09 / 1.93 / 1.17% | 1.01 / 0.70 / 1.29% | **1.40 / 1.38 / 1.21%** | < 3.0% | 2.44 / 2.23 / 2.11% | **3/3 PASS** |

### 5.2 验证状态清单（诚实区分已实测 vs 尚未执行）

| 验证层级 | 当前状态 | 精确实测证据 | 尚未完成的真实缺口 |
|---|---|---|---|
| **Verilog-2001 静态规范** | **已通过** | `lint_verilog.py`: **39 / 39 文件 `0 errors`**；可综合 RTL 除 `remap_bilinear` 2^N `BUF_ROWS` 取模外 **0 个 `/` `%`** | 无 |
| **RTL 逐比特仿真 (`iverilog -g2001`)** | **已通过** | **13 / 13 Testbench 全部 `0 error PASS`**（含 `tb_omnistereo_pg200` 与 11 模块 `tb_stereo_vision_top` `1536/1536 0-err`、`tb_hdmi_hud_quad` 渲染验证） | 尚未在 `1280×720×128` 满尺寸下跑门级/后仿（单帧仿真仅 64×24×32 与 64×32） |
| **PDS 2025.2 综合/布局布线** | **未运行** | `championship_synth_wrap.v` 通过 `iverilog -g2001` 相对路径编译（`EXIT=0`），`build_championship.tcl` 语法对齐 `01_code` | **尚未实跑 `pds_shell.exe -file build_championship.tcl`**！真实的 PG2L200H LUT6/BRAM36K/APM 占用、`Fmax`/WNS、`Sdm-2010` 告警数均为**理论估算，未获 PDS 官方实测报告** |
| **真板硬件外设打通** | **部分通过** | `01_code` 已真板验证双摄 SCCB/DVP (640×480) + DDR3 校准 + 串口抓图 (`PASS=33, FAIL=0`) | **核心大缺口**：1) `01_code` 尚未接入 `OmniStereo-PG200`；2) 缺少真板 **RGMII 千兆网 MAC+IP+UDP 协议栈**；3) 缺少真板 **MS7210 HDMI TX I2C 初始化与时序驱动**；4) 双摄 VTS `0` 行锁相未上板实测 |
| **真实物理光学与标定** | **未执行** | 合成棋盘格与物理光追压测全绿 (`0.151px` 竖直残差、`12/12 PASS`) | 尚未用游标卡尺和亚光棋盘格实测 `Double_OV5640` 真实物理基线 $b$ 与等效焦距 $f$，尚未采集真机 12 工况误差表 |
| **上位机 WebGL2 指挥舱** | **已通过** | `--self-test` 全过（含 `/api/omni_solve` `MAE=0.102px`），实机浏览器 QA (`1440×900`) `0` Console 错误、`18,000 PTS · 144 FPS` | 尚未与真板千兆网口 `:5005` 进行持续满载（60+ Mbps）真流联调 |

---

## 6. 坦诚暴露的六大核心技术瓶颈与架构风险（请 Claude 重点审查并开药方！）

> **致 Claude：** 以下 6 项是我们目前最真实、最致命的底层工程与竞赛瓶颈，绝不掩饰。请你基于以下精确分析，帮我们制定**可落地、极致榨干 PG2L200H 性能且能直接拿国一**的优化方案！

### 瓶颈 1：硅片级 `Fmax` 瓶颈与“1 拍 128 视差并行” vs “多拍视差折叠”的根本架构抉择
- **现状问题：**
  - 当前 `sgm_5path_omni.v`、`ad_census7_omni.v`、`subpixel_lrc_med_omni.v` 均为 **每时钟周期 1 像素、全展开 `DMAX = 128` 路并行**。
  - 在 `sgm_5path_omni.v` 中，尽管我们已经用预存行最小边车 BRAM 砍掉了跨行 (`45°/90°/135°`) 读路径上的 3 棵 128 宽比较树，但 **水平正向 `0°` (`L_l`) 与水平反向 `180°` (`L_r`) 仍存在严格 1 周期环路反馈依赖**：`L_l(x)` 必须在本拍完成 `sgm_step_premin`（4 选 1 比较 + 加减饱和）**并紧接着过 `min_vec_tree`（128→1 的 7 级比较器树）** 才能供下一拍 `L_l(x+1)` 使用！在紫光 `PG2L200H-6` 器件上，这极可能成为 `Fmax` 卡在 `50~70 MHz` 甚至布线拥塞的致命瓶颈！
  - 此外，`DMAX = 128` 全展开的组合逻辑 + 5 路径向量导致估算 `LUT6` 约 `~70K+`，在 720P×128 下可能引发严重的局部布线拥塞。
- **关键算术机会（请 Claude 重点评估）：**
  - `1280×720@30fps` 的有效像素率仅 **`27.65 MHz`**（含消隐约 `37~40 MHz`），`640×480@60fps` 仅 **`18.43 MHz`**！
  - 若 FPGA 核心时钟跑在 **`120 ~ 148.5 MHz`**，我们每个像素拥有 **3 ~ 4 个时钟周期**的富余算力预算！
  - **架构拷问：**
    1. 是否应当将 `OmniStereo-PG200` 改造为 **4× 视差时分折叠架构（每拍算 32 个视差，4 拍完成 128 级视差，核心频率冲 `148.5 MHz`）**？这样可直接把 `LUT6` 与布线拥塞暴砍 **~70%**，还能自然把 `0°/180°` 反馈环路拆成 4 级流水，彻底根除 `min_vec_tree` 关键路径！
    2. 或者在全展开模式下，对 `0°/180°` 采用 **1-pixel 滞后最小值近似**（用 `min(L(x-2))` 代替 `min(L(x-1))`，误差微乎其微但直接斩断 7 级比较树闭环），哪种方案在 `PG2L200H-6` 上综合面积/时序/精度综合最优？

### 瓶颈 2：真实物理光学基线风险（如果 `Double_OV5640` 真实基线仅 $b \approx 30\text{ mm}$ 怎么办？）
- **现状问题：**
  - 12 工况 `12/12 PASS` 仿真基于 `fx = 800 px, b = 80 mm`（$f \cdot b = 64,000$），在 $Z=3000\text{ mm}$ 处视差 $d = 21.33\text{ px}$，`dispMAE = 0.093 px` 对应深度误差仅 `0.44%`。
  - **致命风险：** 交接文档提到官方 `Double_OV5640` 一体 PCB 的两颗镜头中心距可能仅 **`b ≈ 30 mm`（甚至未实测确认）**！若 $b = 30\text{ mm}$：
    - 在 VGA（$f \approx 450\text{ px}$）下，$Z = 3.0\text{ m}$ 时视差仅 $d = 4.5\text{ px}$，即使亚像素误差做到 `0.10 px`，深度量化误差也有 `2.22%`，稍有噪声就会突破 `3%` 红线；
    - 升至 720P（$f \approx 900\text{ px}$）后，$Z = 3.0\text{ m}$ 视差升至 $d = 9.0\text{ px}$，`0.10 px` 对应 `1.11%` 深度误差，但此时 0.5m 处视差 $d = 54\text{ px} < 128$ 反而绰绰有余！
- **请 Claude 设计：** 针对 `Double_OV5640` 真实小基线（`b = 30~60 mm`）场景，如何在**算法层（如更优亚像素、置信度加权时域 IIR 融合、高分辨率 ROI / 720P 满血）+ PC 计量层（多帧点云配准叠加、强鲁棒平面约束 PCA）**构建双重保险，确保即便 `b = 30 mm` 依然稳压 `0.5m<1% / 1m<1.5% / 2m<2% / 3m<3%`？

### 瓶颈 3：弱纹理 / 高反光包裹 + 硬件 CCL 倾斜桌面粘连问题
- **现状问题：**
  1. 快递现场常出现纯白泡沫箱、牛皮纸无纹理面、反光透明胶带；纯局部 7×7 AD-Census + 5 路径 SGM 在大面积纯色弱纹理区域仍会出现视差空洞或平面起伏。
  2. 当前硬件 [ccl_3d_locator.v](../../../hardware/fpga_core/ccl_3d_locator.v) 仅基于静态固定视差带 `[cfg_ccl_d_min, cfg_ccl_d_max]` 做前景二值化，当摄像头俯拍倾斜桌面时，桌面近端与前景物体具有相同视差，**硬件 CCL 会把桌面和包裹粘连成一个大框！**
- **请 Claude 评估创新方案：**
  - **硬件 V-Disparity / 线性行相关背景减除：** 倾斜平面在校正图像中满足精确线性关系 $d_{\text{table}}(y) = \lfloor (a \cdot y + b) \gg s \rfloor$！只需在 `ccl_3d_locator.v` 入口增加 1 个乘加器（或每行加步长 `a`，**零乘法器**），判断 `disp_q4 > d_table(y) + margin`，即可在 **FPGA 纯硬件内实现实时自动扣桌面 + 精准前景分离**！
  - 在弱纹理与反光抗性方面，能否在 FPGA 侧增加**置信度输出通道（Confidence Map）**、**跨帧 DDR3 时域 IIR 置信度融合**或**多尺度聚合 / 硬件引导滤波**？

### 瓶颈 4：从“仿真闭环”到“真板全链路点亮”的三大硬件壳体缺口
- **现状问题：** `stereo_vision_top.v` 目前是纯流式视觉核，真正烧录上盘古 200Pro+ 还需要打通 4 个真板外设驱动：
  1. **双目 DVP 同步采集 + VTS 闭环写入：** 把 `01_code` 已验证的 `dvp_rx.v` + `i2c_master.v` 抽离出来（不依赖原 RISC-V 软核或仅留极简状态机初始化双 OV5640），并真正把 `stereo_sync_align.v` 的 `vts_adj_req/val` 接入 `i2c_master` 实现真机 `0` 行偏差锁相！
  2. **DDR3 多端口帧存仲裁：** 复用 `01_code/vsrc/ddr3_ip` (已校准通过)，搭建 4~6 端口 AXI/FIFO 帧存仲裁器（写左/右帧、读出送 `remap_bilinear`、写深度帧、读出送 HDMI 四分屏与千兆网 UDP）。
  3. **千兆网 RGMII + ARP/IPv4/UDP 硬件栈：** 盘古 200Pro+ 使用 `RTL8211F`（RGMII 接口），需构建 `rgmii_rx/tx` (IDDR/ODDR) + `eth_mac` + `arp_responder` + `ipv4_udp_wrap` 与我们的 `udp_packet_framer.v` + `udp_ipg_pacer.v` 对接。
  4. **MS7210 HDMI TX 真机驱动：** I2C 配置 `MS7210` 输出 `1280×720@60Hz`（`74.25 MHz` 像素时钟），同步驱动 `hdmi_hud_quad.v`（并妥善处理 `MS7210` 与 `RTL8211F` 共用 `RSTN_OUT=G25` 的复位顺序）。

### 瓶颈 5：极线校正 `remap_bilinear.v` 在真实镜头畸变下的行缓存与取模细节
- **现状问题：**
  - `remap_bilinear.v` 当前使用 `BUF_ROWS = 64` 行循环缓存（仅覆盖垂直畸变/安装倾角 $\pm 31$ 行）；如果两颗 OV5640 支架存在微小俯仰/滚转差，720P 下畸变偏移可能超过 32 行导致截断；且其内部仍保留 `% BUF_ROWS` 写法（虽然 `64` 会被综合为 `[5:0]`，但显式改用位掩码更规范）。
  - 另外，`grid_lut_interp.v` 使用 `16×16` 稀疏网格线性插值，对于大广角高阶径向畸变（`k1, k2`），需评估 720P 下边缘最大像素插值误差是否仍满足 `< 0.25 px`（或采用 `8×8` 网格 / 残差补偿）。

### 瓶颈 6：上位机多目标计量、实流抗压与答辩现场容错
- **现状问题：**
  - `workstation_3d.py` 当前默认假设桌面上只有 **1 个最大连通目标** 做 PCA OBB 与体积积分；若赛题现场/盲测同时摆放 **2~3 个包裹**（与 FPGA 侧 TOP-4 CCL 对齐），上位机应支持**多目标 3D 聚类分割（欧氏聚类 / 2D 连通域投影）+ 多 OBB 同步测量与抓放排序**！
  - `command_center_server.py` 目前在 `fpga_udp` 模式下每次收满一帧直接走 Python 单线程分析，在高分辨率（640×480 / 1280×720 @ 30fps）下需评估 `aiohttp` + `numpy` + `cv2` 吞吐瓶颈（是否需要独立 UDP 收包线程 + 双缓冲无锁切换 + 降采样点云加速 + 真实流录制/一键回放防现场断网翻车机制）。

---

## 7. 给 Claude 的明确评审任务与期望产出

请你（Claude）作为**资深 FPGA 芯片架构师 + 双目计算机视觉专家 + 集创赛国一指导教练**，通读上述现状与瓶颈后，向我们输出一份**极具深度、可执行、分优先级的《终极冲冠优化方案》**，重点回答并给出具体设计：

1. **【P0 · 硅片微架构与时序攻关】** 对比“全展开 + 1-px 滞后 `min` 近似” vs “2×/4× 视差时分折叠（148.5MHz）”在 `PG2L200H-6` 上的 LUT/BRAM/`Fmax` 权衡，给出 `sgm_5path_omni.v`、`ad_census7_omni.v`、`subpixel_lrc_med_omni.v` 的精确流水线切分与 PDS 时序收敛策略（包含我们跑完 `pds_shell.exe` 后如何按报告迭代优化）。
2. **【P0 · 真板全链路合体架构图】** 如何从 `01_code` 零风险剥离出纯硬件双摄+DDR3 壳体，补齐 **VTS 自动锁相闭环 + RGMII/UDP 硬件栈 + MS7210 HDMI 驱动 + `G25` 共用复位防冲突**，给出最稳妥的分阶段上板 Bring-up 路线图。
3. **【P1 · 光学小基线与弱纹理终极保险】** 若实测 `Double_OV5640` 基线仅 `30~40 mm`，给出完整的“720P 视差优化 + 置信度引导时域 IIR 融合 + 弱纹理抗噪 + 硬件 V-Disparity 扣桌面 CCL”联合算法与 RTL 改造方案。
4. **【P1 · 上位机与答辩封神升级】** 针对多目标 3D 分割测量、千兆网真流 30fps 性能剖析、现场盲测一键抗崩溃机制（录制回放 + 一键实拍棋盘格标定流 + 量化指标导出 PDF/CSV）给出升级建议。
5. **【批判性挑刺】** 请直接指出我们现有 `OmniStereo-PG200`、12 工况基准脚本、WebGL2 前端或接口契约中任何**隐藏 Bug、数学漏洞、过拟合风险或可能被评委质疑的软肋**，越尖锐越好！

---

## 8. 附：快速复现与基线检查命令（供 Claude 直接调度）

```powershell
# 1. 一键全量回归 (Python 黄金模型 + 5代消融 + 12工况压测 + 39文件Lint + 13/13 iverilog 0-error)
& D:\FPGA\run_morning.ps1

# 2. 启动旗舰 WebGL2 三维视觉指挥舱 (浏览器访问 http://127.0.0.1:8765)
python D:\FPGA\software\host_pc\command_center_server.py --port 8765

# 3. 单独运行 11 模块 OmniStereo-PG200 全系统联合仿真
$env:PATH = "D:\cerc01\oss-cad-suite\bin;D:\cerc01\oss-cad-suite\lib;" + $env:PATH
$env:TEMP = "D:\FPGA\.sim_out"; $env:TMP = "D:\FPGA\.sim_out"; $env:TMPDIR = "D:\FPGA\.sim_out"
iverilog -g2001 -o D:\FPGA\.sim_out\tb_top.vvp hardware\fpga_core\grid_lut_interp.v hardware\fpga_core\remap_bilinear.v hardware\fpga_core\ad_census7_omni.v hardware\fpga_core\sgm_5path_omni.v hardware\fpga_core\subpixel_lrc_med_omni.v hardware\fpga_core\hole_fill_guided.v hardware\fpga_core\ccl_3d_locator.v hardware\fpga_sys\stereo_sync_align.v hardware\fpga_sys\obstacle_5sector.v hardware\fpga_sys\crc16_ccitt.v hardware\fpga_sys\udp_ipg_pacer.v hardware\fpga_sys\udp_packet_framer.v hardware\fpga_sys\turbo_cmap_lut.v hardware\fpga_sys\hdmi_hud_quad.v hardware\fpga_sys\stereo_vision_top.v hardware\fpga_sys\tb_stereo_vision_top.v
vvp D:\FPGA\.sim_out\tb_top.vvp

# 4. 在 PG2L200H-6 上执行 PDS 2025.2 真实综合与资源/Fmax/功耗评估
Set-Location D:\FPGA\hardware\pds_championship
& "D:\PDS_2025.2\PDS_2025.2-ads\bin\pds_shell.exe" -file build_championship.tcl
```
