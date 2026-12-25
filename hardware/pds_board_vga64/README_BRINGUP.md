# `hardware/pds_board_vga64` — 盘古 200 (PG2L200H) 真板合体独立工程目录

> **隔离红线**：本目录完全独立于已验证的 `D:\FPGA\01_code\` 基线目录（`01_code` 保持只读 0 改动，其 SHA-256 登记见 `BASELINE_SHA256.txt`）。

## 硬件真板核定事实
- **主晶振**：`D18` = **27.000 MHz**（`37.037 ns`），通过片上 `GPLL` 生成：
  - `core_clk = 54.000 MHz`（`18.518 ns`，覆盖 `VGA@30fps` 吞吐的 **5.86×**，在 `PG2L200H-6` 实测 PnR `Fmax` 下全角收敛余量 >2.7 ns）；
  - `mac_clk = 125.000 MHz`（RTL8211F RGMII 千兆网）；
  - `hdmi_clk = 74.250 MHz`（MS7210 720p60 四分屏 HUD）。
- **共享复位**：`G25 (RSTN_OUT)` 同时连接 `RTL8211F` 与 `MS7210`，由 `rtl/board_reset_ctrl.v` **唯一驱动**。
- **OV5640 帧长**：VGA 模式 `VTS_NOMINAL = 984`（来源 `01_code/sim/ov5640_regs.h`），720p 模式 `VTS_NOMINAL = 740`（来源 `hardware/vendor/ov5640_fmc_demo/reg_config.v`），由 `rtl/dual_cam_timestamp_pair.v` 6 态闭环执行单目延缓与恢复。

## 渐进式上板四步走（每次只改一个变量）
1. **Step 1（双目 + 公共时间戳 + DDR3 原图回读）**：复用 `01_code` DDR3 IP 与双目 SCCB/DVP 解析，接入 `dual_cam_timestamp_pair.v` 验证双目 640×480 帧完整配对与真实 `skew_ticks`。
2. **Step 2（千兆网 UDP v2 硬件测试图）**：接入 `RTL8211F` RGMII + `udp_ipg_pacer.v` + `udp_packet_framer.v`，先发纯彩条验证 PC `FrameReceiver` 10 分钟 0 错包。
3. **Step 3（非旁路极线校正 + v3 反扫融合 D64 深度引擎）**：接入 `remap_bilinear.v`（带环形行覆盖保护）+ `ad_census7_omni.v` + `sgm_5path_wta_fused.v` + `ccl_3d_locator.v`（2D 平面硬件扣桌）+ `obstacle_5sector.v`（4 态安全雷达）。
4. **Step 4（HDMI 四分屏本地热备份）**：复用 `hardware/vendor/hdmi_out/hdmi/ms7210_ctl.v` + `hdmi_hud_quad.v` 输出 720p60 2×2 四分屏。
