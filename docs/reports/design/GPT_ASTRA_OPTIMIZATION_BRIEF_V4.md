# OmniStereo-PG200 v3 → v4 极限微架构与全链路性能压榨评审交接书（致 GPT Astra）

> **日期**：2026-12-16  
> **赛题**：第十一届全国大学生集成电路创新创业大赛（集创赛）· 紫光同创杯 · 方向一《具身智能的“眼睛”——双目立体视觉与三维实时测量系统》  
> **目标芯片**：紫光同创 `PG2L200H-6 FBB676`（盘古 200：`159,800 LUT` / `319,600 FF` / `39,500 LUTM` / `415 DRM36K` / `740 APM`）  
> **EDA 工具**：PDS `2025.2 <build 211867>`（Production Timing Models）  
> **核心工程信条**：**绝不盲目堆资源**——200K LUT / 415 BRAM / 740 APM 是我们的算力红利，但**同等精度与吞吐下，任何冗余的 LUT/FF/BRAM/逻辑级数都是浪费与低能的体现**；反过来，只要能带来**可量化的实测精度、抗噪性、鲁棒性、吞吐或延迟提升**，哪怕是一个函数、一条关键路径、一个位宽、一种滤波算子的微小改动，都必须深挖到底！

---

## 1. 上一轮 GPT 审查整改完成度 & 真实 PDS 2025.2 v3 硅片数据

上一轮 [FINAL_REVIEW.md](file:///d:/FPGA/docs/arch_review/FINAL_REVIEW.md) 提出的全部 P0 + P1 + P2 缺陷已 100% 落地并通过真实 PDS 2025.2 全流程布局布线（[PDS_V3_CHAMPIONSHIP_REPORT.md](file:///d:/FPGA/docs/PDS_V3_CHAMPIONSHIP_REPORT.md)）：

### 1.1 全局硅片资源与时序现状（`640×480 D64`，全展开 `II=1`）
| 维度 | v1（曾失败） | **v3（当前真实 PDS PnR 实测）** | 剩余可用余量 |
| :--- | :---: | :---: | :---: |
| **PnR 状态** | `Place-2019` 失败 | **Place + Route + Timing 全通过（19m42s）** | — |
| **`Adm-4096` / `Verilog-3001`** | `27,066` / `1` | **`0` / `0`** | — |
| **`LUTM`（分布式 RAM）** | `40,883 / 39,500`（103.5% 爆掉） | **`0 / 39,500` (`0.000%`)** | **100% 空闲** |
| **总 `LUT`** | `99,925` (`62.53%`) | **`66,938` 综合 / `71,344` 布线后 (`44.65%`)** | **`~88,456` LUT (55.4%)** |
| **总 `FF`** | `24,149` (`7.56%`) | **`25,366 / 319,600` (`7.94%`)** | **`294,234` FF (92.1%)** |
| **总 `DRM` (BRAM)** | `89`（误落 LUTM） | **`136.0 DRM36K` eq / `137 grid` (`33.01%`)** | **`278` DRM36K (67.0%)** |
| **总 `APM` (DSP)** | `42` (`5.68%`) | **`44 / 740` (`5.95%`)** | **`696` APM (94.0% 几乎全空!)** |
| **布线后 `Fmax` (Slow)** | 无 | **`58.08 MHz` (`17.218 ns`)**，`WHS +0.108 ns` 零 Hold 违例 | 54 MHz GPLL `+1.30 ns` 余量 |

### 1.2 逐模块精确资源剖面（来自 `championship_synth_wrap.snr`）
| 模块实例 | 源码路径 | LUT | FF | DRM36K | APM | 核心问题与压榨空间 |
| :--- | :--- | ---: | ---: | ---: | ---: | :--- |
| **`u_sgm_fused`** | [sgm_5path_wta_fused.v](file:///d:/FPGA/fpga_core/sgm_5path_wta_fused.v) | **41,987** | 7,876 | **91.0** | **0** | 占全片 LUT 的 62.7%！且头号关键路径 `m1_cy[4] -> p1_vec`（**30–31 级逻辑**，`21.36 ns`）卡在 5×5 中值排序网络（每拍 5 轮奇偶交换）；零 APM 利用；尚无边缘感知自适应 `P2` 精细化或折叠对比 |
| **`u_ccl`** | [ccl_3d_locator.v](file:///d:/FPGA/fpga_core/ccl_3d_locator.v) | **11,471** | **6,845** | 0.5 | 5 | 仅 31 标签却耗 11.5K LUT + 6.8K FF（单像素并查表/大寄存器阵列开销巨大），改用**行游程编码 (Run-Length CCL) + BRAM 统计表**有望压降 60%~75% LUT/FF！ |
| **`u_ad`** | [ad_census7_omni.v](file:///d:/FPGA/fpga_core/ad_census7_omni.v) | **8,851** | **7,519** | 3.0 | **0** | 7×7 AD-Census 全展开 64 级并行比较器，可评估位宽裁剪/特征共享/颜色梯度融合（RGB AD + Census）提升暗光与弱纹理抗噪 |
| **`u_remap_l/r`** | [remap_bilinear.v](file:///d:/FPGA/fpga_core/remap_bilinear.v) | 895 | 1,163 | **32.0** | 14 | 16 行环形行存；待升级真实棋盘格畸变系数实测 & 网格外延节点修正（消除此前边缘 0.9375px 残差） |
| **`u_lut_l/r`** | [grid_lut_interp.v](file:///d:/FPGA/fpga_core/grid_lut_interp.v) | 457 | 116 | 4.0 | 25 | 25 个 APM 做双线性网格插值，支持 CRC-16 原子热更新 |
| **`u_obs`** | [obstacle_5sector.v](file:///d:/FPGA/fpga_sys/obstacle_5sector.v) | 1,218 | 513 | 0.0 | 0 | 4 态安全避障（`CLEAR/WARN/DANGER/UNKNOWN`）+ 2.7kHz 蜂鸣载频 |
| **`u_hud`** | [hdmi_hud_quad.v](file:///d:/FPGA/fpga_sys/hdmi_hud_quad.v) | 1,223 | 103 | 0.5 | 0 | 720p/VGA 框缩放 + Turbo 伪彩 |
| **`u_fill`** | [hole_fill_guided.v](file:///d:/FPGA/fpga_core/hole_fill_guided.v) | 251 | 258 | 4.5 | 0 | 1D 有界跨度 `MAX_SPAN=24` 补洞（**真机实测发现 1D 水平补洞会在边缘拉出横向彩条，PC 端换成各向同性填充+边缘引导滤波后画质暴涨！** FPGA 侧能否用极低开销近似 2D 边缘引导平滑？） |
| **`u_udp`+`u_pacer`+`u_sync`** | [udp_packet_framer.v](file:///d:/FPGA/fpga_sys/udp_packet_framer.v) | 417 | 416 | 0.5 | 0 | UDP 协议 v2 分片（<=1280B）+ IPG Pacer |

- **功能验证现状**：`42/42` Verilog-2001 Lint `0 errors`；GPT 7 项定向反例 `run_rtl.ps1` `7/7 PASS`；`tb_v3_features.v` `5/5 PASS`；`tb_sgm_5path_wta_fused.v` `1536/1536 0-err`；`tb_stereo_vision_top.v` `1536/1536 0-err`。

---

## 2. 刚刚在真实 PG2L200H 硬件上拿到的第一手物理实测事实（极其关键！）

今天我们直接绕开只读旧基线 `01_code`，新建并烧录了纯 Verilog 连续双目高速流固件 [dual_ov5640_uart_top.v](file:///d:/FPGA/pds_board_vga64/live_uart_dual/rtl/dual_ov5640_uart_top.v)（`LUT 0.55%`, `LUTM 0%`, `DRM 18/415`, `WNS +14.18ns`, `921600 8N2`, `0 CRC err`, `2.02~2.17 FPS` 免复位连续双目实拍），**在真实桌面上拿到了 6 条此前纯仿真绝对测不出来的硬件真相**：

1. **真实物理基线确认为小基线 `B = 30.0 mm`**（通过 40 cm 实拍杯子 `NCC=0.961` 精确互相关 `d_320 = 22.0 px` 与 40 cm 实拍橙子 `Z = 391.8 mm`、直径 `57.5 × 52.1 mm` 交叉锁定；对应 640 宽 `fx ≈ 586 px`）。
   - **关键推论**：在 `B = 30 mm` 小基线下，**3 m 处 1 像素视差对应 `510 mm` 深度变化**！因此 `Q4 (1/16 px)` 还是 `Q6 (1/64 px)` 亚像素、**原生 `720p` 还是 `640×480`**、以及**多帧置信度加权静态融合 / RGB-D 边缘引导**，直接决定了 2m~3m 测量精度能否达标（<2% / <3%）！
2. **物理安装朝向**：双 OV5640 模组 PCB 在盘古 200 FMC 扩展板上**物理旋转了 180°**！必须直接在 OV5640 寄存器层（`0x3820` VFLIP / `0x3821` HMIRROR）硬翻转，翻转后 `CAM1 = 物理左目`、`CAM2 = 物理右目`，中心竖直极线偏差 **`dy = 0 px`**（机械平行度极佳，但四角镜头桶形畸变尚未标定）。
3. **异步双摄相位漂移**：当前两颗 OV5640 使用模组板载独立晶振自由运行 `640×480@30fps`（PCLK ≈ 56 MHz），实测自由抓帧相位差 `skew ≈ 7.3 ms`（约 220 行！）。**必须在硬件层启用 [dual_cam_timestamp_pair.v](file:///d:/FPGA/pds_board_vga64/rtl/dual_cam_timestamp_pair.v) 的 VTS (`0x380E/0x380F`) 闭环锁相**把左右帧差收敛到 `≤ 1 行`（目标 `0 行`），否则运动物体会产生伪视差！
4. **真实室内暗光与曝光失配**：官方默认 OV5640 表室内极暗（平均灰度仅 `7.9/255`），提高 AE 目标寄存器（`0x3A0F=0x48` 等）后升至 `37~45/255`，但左右两颗摄像头各自独立跑 AE/AGC 仍存在亮度差（实测 `37.3` vs `44.9`），容易破坏纯 AD 代价项！**需要评估在 FPGA 侧用 Census / ZNCC / 梯度代价为主，或做硬件行级均值归一化 / 联合曝光同步（用主摄读出的曝光值 `0x3500..0x3502` + 增益 `0x350A..0x350B` 锁定写给从摄！）**。
5. **真实场景 1D 补洞弊端 & 2D 边缘引导巨大收益**：
   - 真机实拍 DS100 示波器盒（含周期正弦波纹理）与透明水杯、橙子时，1D 水平补洞会在暗墙边缘拉出严重横向彩条，且过大高斯补洞会把前景杯子深度涂抹到暗墙背景上；
   - 改用**紧致各向同性支持填充 + 边缘引导滤波（Guided Filter）**后，橙子球体轮廓、DS100 盒面与桌面/背景层次分明。
6. **RGB-D 混合识别真板实测突破**：
   - 仅靠几何 RANSAC 扣桌时，若物体占画面比例大，容易把竖直盒面误判成水平桌面；
   - 在 PC 端接入 **`onnxruntime` YOLOv8n（CPU 77.5 ms）+ 室内白名单 + 避底边核心深度采样 + 无标签深度平台兜底**（[rgbd_detector.py](file:///d:/FPGA/host_pc/rgbd_detector.py)），已在真板 `160×120` 灰度流上实现 **40 cm 橙子精准框选（`70%` 置信度）、测距 `391.8 mm`（误差 ~2%）、直径 `57.5×52.1 mm`**！
   - 当前唯一临时带宽瓶颈是无网线只能走 `COM9 @ 921600`（物理上限 `83.8 KB/s` → `2.18 FPS`）；千兆网线 + HDMI 线即将到位，届时带宽扩大 **1,370 倍**。

---

## 3. 核心关键代码与证据索引（供逐行深度审查）

- **FPGA 立体视觉主链 v3**：
  - [stereo_vision_top.v](file:///d:/FPGA/fpga_sys/stereo_vision_top.v)
  - [remap_bilinear.v](file:///d:/FPGA/fpga_core/remap_bilinear.v) · [grid_lut_interp.v](file:///d:/FPGA/fpga_core/grid_lut_interp.v)
  - [ad_census7_omni.v](file:///d:/FPGA/fpga_core/ad_census7_omni.v)
  - [sgm_5path_wta_fused.v](file:///d:/FPGA/fpga_core/sgm_5path_wta_fused.v)
  - [hole_fill_guided.v](file:///d:/FPGA/fpga_core/hole_fill_guided.v)
  - [ccl_3d_locator.v](file:///d:/FPGA/fpga_core/ccl_3d_locator.v)
  - [obstacle_5sector.v](file:///d:/FPGA/fpga_sys/obstacle_5sector.v) · [hdmi_hud_quad.v](file:///d:/FPGA/fpga_sys/hdmi_hud_quad.v) · [udp_packet_framer.v](file:///d:/FPGA/fpga_sys/udp_packet_framer.v)
- **真板驱动与合体脚手架**：
  - [dual_ov5640_uart_top.v](file:///d:/FPGA/pds_board_vga64/live_uart_dual/rtl/dual_ov5640_uart_top.v) · [ov5640_dual_init.v](file:///d:/FPGA/pds_board_vga64/live_uart_dual/rtl/ov5640_dual_init.v)
  - [dual_cam_timestamp_pair.v](file:///d:/FPGA/pds_board_vga64/rtl/dual_cam_timestamp_pair.v) · [board_reset_ctrl.v](file:///d:/FPGA/pds_board_vga64/rtl/board_reset_ctrl.v)
- **黄金模型、真机上位机与检测/计量链**：
  - [stereo_golden.py](file:///d:/FPGA/sim_python/stereo_golden.py) · [honest_blind_benchmark.py](file:///d:/FPGA/sim_python/honest_blind_benchmark.py) · [calib_and_lut.py](file:///d:/FPGA/sim_python/calib_and_lut.py)
  - [workstation_3d.py](file:///d:/FPGA/host_pc/workstation_3d.py) · [dual_ov5640_serial.py](file:///d:/FPGA/host_pc/dual_ov5640_serial.py) · [rgbd_detector.py](file:///d:/FPGA/host_pc/rgbd_detector.py) · [command_center_server.py](file:///d:/FPGA/host_pc/command_center_server.py)
- **PDS v3 原始报告**：
  - [championship_synth_wrap.snr](file:///d:/FPGA/.sim_out/pds_v3_verify/prj_tasks/syn_1/synthesize/championship_synth_wrap.snr) · [championship_synth_wrap.rtr](file:///d:/FPGA/.sim_out/pds_v3_verify/prj_tasks/pnr_1/report_timing/championship_synth_wrap.rtr)
