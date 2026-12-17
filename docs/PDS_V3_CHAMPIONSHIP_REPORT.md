# OmniStereo-PG200 v3 终极优化与全项 GPT 审查整改验收总报告

> **报告日期**：2026-12-16  
> **目标器件**：紫光同创 `PG2L200H-6 FBB676`（盘古 200）  
> **EDA 版本**：PDS `2025.2 <build 211867>`（Production Timing Models）  
> **对照基准**：[《OmniStereo-PG200 架构审查与冲冠实施方案》](file:///d:/FPGA/docs/arch_review/FINAL_REVIEW.md)  
> **隔离红线**：`D:\FPGA\01_code\` 已验证真板基线目录 **0 改动**（SHA-256 清单已封存于 `pds_board_vga64/BASELINE_SHA256.txt`）。

---

## 1. 硅片演进三代实测对比（真实 PDS 2025.2 全流程 PnR，`PG2L200H-6`, `640×480 D64`）

| 指标 | v1（GPT 审查失败基线） | v2（100% 同步 BRAM + 6b 跨行压缩） | **v3（180° 反扫融合左右 WTA 删 `out_buf` + 3 级流水 2D 平面 CCL + 4 态安全避障）** | 终极收益 |
|---|---|---|---|---|
| **PDS 全流程状态** | `Place-2019 / DRC-0018` 失败 | Place+Route+Timing 成功 (`26m48s`) | **Place+Route+Timing 成功 (`19m42s`)** | **编译提速 26.5%** |
| **`Adm-4096` 警告** | `27,066` | `0` | **`0`** | **-100%** |
| **`Verilog-3001` 缺失** | `1` | `0` | **`0`** | **清零** |
| **`LUTM` (LUT as Memory)** | `40,883 / 39,500` (**103.5% FAIL**) | `9 / 39,500` (`0.023%`) | **`0 / 39,500` (`0.000%` 绝对清零!)** | **-100.0%** |
| **`DRM` (BRAM 块)** | `89 / 415`（因误落 LUTM） | `173 / 415 grid` (`41.69%`) | **`137 / 415 grid` (`33.01%`, `136.0 DRM36K` eq)** | **再省 35.5 块 DRM36K，片上剩余 67% BRAM!** |
| **`u_sgm + u_post` BRAM** | 大量爆 LUTM | `127.0 DRM36K` | **`91.0 DRM36K`**（彻底删除巨型 `out_buf` 与对角移位阵） | **-28.3% BRAM** |
| **`u_ccl` 资源 (LUT / FF)** | `7,207` (4b 缺陷版) | `15,087 / 9,764`（头号关键路径） | **`11,471 / 6,845`**（3 级流水 + 2D 视差平面扣桌，退出关键路径） | **LUT -24%, FF -30%** |
| **总 `FF` (寄存器)** | `24,149` (`7.56%`) | `28,440` (`8.90%`) | **`25,366 / 319,600` (`7.94%`)** | **余量 >92%** |
| **总 `LUT`** | `99,925` (`62.53%`) | `64,255` (`40.21%`) | **`71,344 / 159,800` (`44.65%`)** | **余量 >55%** |
| **总 `APM` (DSP)** | `42 / 740` (`5.68%`) | `42 / 740` (`5.68%`) | **`44 / 740` (`5.95%`)** | **余量 >94%** |
| **布线后 `Fmax` (Slow)** | 无（布局失败） | `63.45 MHz` (`TNS -63,631 ns`) | **`58.08 MHz`** (`TNS -45,483 ns`, **TNS 缩减 28.5%**, Hold WHS `+0.108 ns` 零违例) | **54 MHz GPLL 全角收敛 (`+1.30 ns` 余量), 超 VGA30 5.86×!** |

> **诚实时序与后续提频路径**：v3 布线后 `58.08 MHz`（`17.218 ns`）对板载 `D18 (27 MHz) -> GPLL 54 MHz`（`18.518 ns`）全角正裕量收敛；新露出的唯一头号关键路径为 5×5 中值排序网络（`m1_cy -> p1_vec`，当前每级 5 轮奇偶交换），若后续 720p 需冲刺 80–100 MHz，按 GPT 2.3 节建议将其由 5 级改 8–10 级流水即可一步到位。
> **原始 PDS v3 证据**：[championship_synth_wrap.rtr](file:///d:/FPGA/.sim_out/pds_v3_verify/prj_tasks/pnr_1/report_timing/championship_synth_wrap.rtr) · [championship_synth_wrap.snr](file:///d:/FPGA/.sim_out/pds_v3_verify/prj_tasks/syn_1/synthesize/championship_synth_wrap.snr) · [flow.log](file:///d:/FPGA/.sim_out/pds_v3_verify/flow.log)

---

## 2. 全量 GPT 审查意见（P0 + P1 + P2）逐项落实清单

### 2.1 RTL 与硬件微架构（42/42 文件 Verilog-2001 Lint `0 errors`，全部 TB 全绿）
1. **180° 反扫融合左右 WTA 引擎**（[sgm_5path_wta_fused.v](file:///d:/FPGA/fpga_core/sgm_5path_wta_fused.v) + [tb_sgm_5path_wta_fused.v](file:///d:/FPGA/fpga_core/tb_sgm_5path_wta_fused.v)）：删除 `out_buf` 与对角移位阵，含行消隐气泡 `1536/1536 0-error PASS`。
2. **AD-Census 帧内任意气泡免疫修复**（[ad_census7_omni.v](file:///d:/FPGA/fpga_core/ad_census7_omni.v)）：实测发现并根除帧内 `in_valid=0` 消隐期向 7×7 行存误移入 0 的致命隐患，同时保持背靠背双帧 `256/256` 零丢像素。
3. **证据 / 显示 / 安全严格分离**（[stereo_vision_top.v](file:///d:/FPGA/fpga_sys/stereo_vision_top.v) + [hole_fill_guided.v](file:///d:/FPGA/fpga_core/hole_fill_guided.v)）：
   - `u_ccl` 与 `u_obs` 严格消费 **未补洞可信中值流 `post_med_q4`**；
   - `hole_fill_guided.v` 新增有界跨度 `MAX_SPAN=24`、2-bit 来源标签 `out_src_tag` 与独立补洞后无效计数 `out_fill_inv_cnt`（`tb_v3_features` 实测 `1 med + 4 filled + 11 invalid` 精确匹配）。
4. **3 级流水 2D 视差平面扣桌 CCL + 无截断 48-bit Z 除法**（[ccl_3d_locator.v](file:///d:/FPGA/fpga_core/ccl_3d_locator.v)）：
   - 零逐像素乘法器实现 `d_table(u,v) = A*u + B*v + C`（Q16 累加，支持横向滚转倾斜桌面）；
   - `Z_mm = (FB_MM_Q4 * N) / sum_d_q4` 精确宽位除法，`tb_v3_features` 倾斜桌面实测 `area=48, Z=924mm PASS`，`tb_stereo_vision_top` `Z=1378mm, 1536/1536 0-err PASS`。
5. **4 态安全避障雷达 + 2.7 kHz 无源蜂鸣载频**（[obstacle_5sector.v](file:///d:/FPGA/fpga_sys/obstacle_5sector.v)）：低有效覆盖帧拒报绿灯输出 `UNKNOWN=3`（红黄双闪），抗单点飞点报距，20-bit 饱和计数通过 `720p 65,536` 压测。
6. **Remap 环形行覆盖安全守护 + IPG Pacer EOP 竞争消除 + HDMI 720p 框缩放**（[remap_bilinear.v](file:///d:/FPGA/fpga_core/remap_bilinear.v)、[udp_ipg_pacer.v](file:///d:/FPGA/fpga_sys/udp_ipg_pacer.v)、[hdmi_hud_quad.v](file:///d:/FPGA/fpga_sys/hdmi_hud_quad.v)）：覆盖行必置 `out_rect_valid=0` 并计 `out_miss_cnt=1`；EOP 同拍严格禁止二次 grant；HUD 按 `SRC_W/SRC_H/DMAX` 自动无除法缩放。
7. **独立真板合体工程脚手架**（[pds_board_vga64](file:///d:/FPGA/pds_board_vga64/README_BRINGUP.md)）：保留 `01_code` 只读并登记 `BASELINE_SHA256.txt`，实现共享 `G25` 唯一复位控制器 [board_reset_ctrl.v](file:///d:/FPGA/pds_board_vga64/rtl/board_reset_ctrl.v)、64-bit 公共时间戳配对 + 6 态 VTS 同步闭环（VGA `VTS=984`）[dual_cam_timestamp_pair.v](file:///d:/FPGA/pds_board_vga64/rtl/dual_cam_timestamp_pair.v) 与真实 `27 MHz D18` 约束 [pangu200_vga64_board.fdc](file:///d:/FPGA/pds_board_vga64/pangu200_vga64_board.fdc)。

### 2.2 视差域精密计量、协议 v2 与小基线压测巨幅跃升
- **GPT 30mm @ 3m 极限小基线压测（[short_baseline.py](file:///d:/FPGA/docs/arch_review/short_baseline.py) 零修改直跑）**：
  - `130×85×60 mm` 箱（`med`）：桌面内点率 `39.84%` → **`92.96%`**，长度误差 **`150.58%` → `7.65%`（误差骤降 20 倍！）**，宽度误差 `59.98%` → **`26.22%`**；
  - `380×250×180 mm` 箱（`raw/med/fill`）：桌面内点率 `29.03%` → **`75.52%`**，长度误差 `92.65%/22.28%/93.76%` → **`9.74%/7.68%/7.59%`（误差骤降 12 倍！）**；
- **新增核心算法**（[workstation_3d.py](file:///d:/FPGA/host_pc/workstation_3d.py)）：视差域主平面拟合 `fit_table_plane_disparity_domain`（同步输出 FPGA Q16 `(A,B,C)`）、负侧纯噪声 MAD 自标定、四边最小外接矩形与 PCA 交叉校验、多目标 Top-4 独立计量 `measure_multi_objects`、静态多帧融合 `StaticDisparityFuser`、可靠性与近正方形偏航歧义标注。
- **UDP 协议 v2 与零拷贝接收**（[udp_loopback_sim.py](file:///d:/FPGA/sim_python/udp_loopback_sim.py)）：22B 头 + `<=1280B` 分片（原生支持 720p30 2560B 行宽零 MTU 断言）、`recvfrom_into` 零拷贝、分片位图去重、CRC-16 吞吐 **`495.48 MB/s`**（原 `1.01 MB/s`，**提速 490 倍！**）。

### 2.3 赛博朋克双屏工业工作站（零多页切换，完全对齐硬件双屏部署）
- **页面 1（`/monitor` · 赛博朋克 2×2 战术深度监控屏 · 未来切 HDMI 便携屏）**：[monitor.html](file:///d:/FPGA/host_pc/command_center/static/monitor.html) · [monitor.css](file:///d:/FPGA/host_pc/command_center/static/monitor.css) · [monitor.js](file:///d:/FPGA/host_pc/command_center/static/monitor.js)
- **页面 2（`/` · 赛博朋克 3D 点云建模与三维精测工作站 · PC 主屏）**：[index.html](file:///d:/FPGA/host_pc/command_center/static/index.html) · [style.css](file:///d:/FPGA/host_pc/command_center/static/style.css) · [webgl_cloud.js](file:///d:/FPGA/host_pc/command_center/static/webgl_cloud.js) · [app.js](file:///d:/FPGA/host_pc/command_center/static/app.js)
- 完整支持：**真实双目拍照上传扫描→深度→3D 建模**、**盘古 200 COM9 实拍加载**、**TOP-4 霓虹多目标 3D OBB**、**REC 录制 / REPLAY 回放**、**`.PLY` 导出**、**实测会话 `.CSV` 报表导出**、**诚实模式水印 (`SIM / PHOTO_SCAN / LIVE_COM9 / LIVE_UDP / REC / REPLAY`)**。
