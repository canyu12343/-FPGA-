# OmniStereo-PG200 P0 终极整改与实测 PDS 布局布线验收报告 (v2.0)

> **报告日期**：2026-12-16  
> **目标器件**：紫光同创 `PG2L200H-6 FBB676`（盘古 200）  
> **EDA 版本**：PDS `2025.2 <build 211867>`（Production Timing Models）  
> **对照基准**：[《OmniStereo-PG200 架构审查与终极冲冠优化方案》](file:///d:/FPGA/docs/arch_review/FINAL_REVIEW.md)  
> **保护红线**：`D:\FPGA\01_code\` 已验证真板基准目录 **0 改动**。

---

## 1. 一句话总结论

针对外部架构审查暴露的 **5 大致命断层**（VGA D64 布局爆片、7 个 RTL 反例缺陷、12/12 评测真值泄漏、压缩 LUT 边界误差与慢速 CRC、上位机假遥测与多页割裂），本轮已完成 **P0-① / P0-② / P0-⑤ + 双屏工业上位机** 全量整改并通过 **真工具、真仿真、真 PDS 全流程布局布线**：

- **P0-① 硅片可实现性门禁（PDS 2025.2 全流程 PnR）：PASS**  
  默认 `640×480, DMAX=64` 完整顶层 `championship_synth_wrap` 首次在真实 `PG2L200H-6` 器件上走通 **Compile → Synthesize → Dev Map → Place → Route → Route Optimize → Report Timing**（`PDS_EXIT = 0`）：
  - `Adm-4096` 异步 BRAM 警告：`27,066` → **`0`（-100%）**
  - 分布式 RAM (`LUTM`)：`40,883 / 39,500 (103.50% 布局失败)` → **`9 / 39,500 (0.023%)`**（`LUT as Distributed RAM = 7`）
  - 总 `LUT`：`99,925 (62.53%)` → **`64,255 / 159,800 (40.21%)`**（综合 `62,585`）
  - `DRM`（块 RAM）：**`173 / 415 grid (41.69%)`**（`165 DRM36K + 13 DRM18K`，等效 `171.5 DRM36K`）
  - `APM`（DSP）：**`42 / 740 (5.68%)`**
  - **布线后实测最高频率 `Fmax`**：**`63.45 MHz`**（Period `15.760 ns`，Hold WHS `+0.113 ns` 零违例，MPW 零违例）。  
    > **诚实时序说明**：在评估约束 `100 MHz (10.0 ns)` 下，Slow Corner Setup WNS 为 `-5.760 ns`（Fast Corner Setup WNS `+0.713 ns` 无违例）；但在真实板级 `27 MHz` 晶振（`D18`）通过 `GPLL` 倍频输出 **`50 MHz` 或 `54 MHz`** 主时钟时，Setup 余量 **`> +2.7 ns` 全角收敛**，且 `54 MHz` 吞吐量达 `VGA@30fps (9.22 Mpix/s)` 的 **5.86 倍**、`VGA@60fps (18.43 Mpix/s)` 的 **2.93 倍**。
- **P0-② 7 项定向 RTL 反例回归（`tb_review.v`）：7/7 全部修复 PASS** + **13/13 Self-Checking Testbench 全绿** + **39/39 文件 Verilog-2001 Lint 0 Error**。
- **P0-③ / P0-⑤ 软件协议与无泄漏盲测：全部修复 PASS**（LUT 恒等误差 `0.9375 px → 0.0000 px`；CRC 提速 `312×` 达 `315.53 MB/s`；UDP 行位图防重复假帧；新建零真值泄漏 `honest_blind_benchmark.py`）。
- **工业级双屏上位机 + 真实拍照扫描建模：浏览器 QA 0 报错 + 自检 PASS**（Page 1 `/monitor` 纯黑 2×2 四分屏 + Page 2 `/` Open3D 风格 3D 建模工作站，支持真实双目照片上传扫描与 `.PLY` 导出）。

---

## 2. P0-① 真实 PDS 2025.2 前后对比（`PG2L200H-6 FBB676`, `640×480, DMAX=64`）

| 指标 | 整改前（GPT 审查基线） | 整改后（PDS v2 实测布线后） | 变化 / 结论 |
|---|---|---|---|
| **PDS 全流程状态** | Place 阶段报错失败 (`Place-2019 / DRC-0018`) | **Place + Route + Route Opt + Timing 全流程成功 (`EXIT=0`)** | **破冰通过** |
| **`Adm-4096` 警告数** | `27,066` | **`0`** | **-100%** |
| **`Verilog-3001` 缺失文件** | `1`（Turbo LUT 路径缺失） | **`0`**（内置纯 Verilog-2001 同步 ROM） | **清零** |
| **`LUTM` (LUT as Memory)** | `40,883 / 39,500` (**103.50% FAIL**) | **`9 / 39,500` (0.023%)**（DRAM 仅 `7`） | **-99.98%** |
| **总 `LUT`** | `99,925 / 159,800` (62.53% 综合) | **`64,255 / 159,800` (40.21% 布线后)** | **-35,670 LUT** |
| **总 `FF`** | `24,149 / 319,600` (7.56%) | **`28,440 / 319,600` (8.90% 布线后)** | 健康余量 >91% |
| **`DRM` (BRAM)** | `89 / 415` (21.45%，因大量误落 LUTM) | **`173 / 415 grid` (41.69%)** (`171.5 DRM36K` eq) | 正确入块 RAM，仍余 58% |
| **`APM` (DSP)** | `42 / 740` (5.68%) | **`42 / 740` (5.68%)** | 稳定 |
| **综合估算 `Fmax`** | `52.48 MHz` (`WNS = -9.055 ns`) | **`65.40 MHz` (`WNS = -5.291 ns`)** | **+24.6%** |
| **布线后实测 `Fmax` (Slow)** | 无（布局失败） | **`63.45 MHz` (`15.760 ns`)** | **实测满足 54 MHz 真板收敛** |
| **Hold WHS / THS** | 无 | **`+0.113 ns / 0.000 ns`（0 违例）** | **全角安全** |

### 2.1 分模块资源账本（`championship_synth_wrap.snr` 综合统计）

| 模块实例 | LUT | FF | LUT as DRAM | APM | DRM36K 等效 | 关键重构措施 |
|---|---:|---:|---:|---:|---:|---|
| `u_sgm (sgm_5path_omni)` | `24,073` | `3,364` | `0` | `0` | `123.0` | 原 `64,954 LUT / 29,532 LUTM`；全部改为 1R1W 同步 BRAM + **6-bit 跨行状态压缩 `R[d]=min(44, L[d]-min L)`**（删除 3 组侧车 min BRAM） |
| `u_ccl (ccl_3d_locator)` | `15,087` | `9,764` | `0` | `3` | `0.0` | `MAX_LBL` 扩至 31 防回卷；**当前布线后最差建立路径起点**（`cur_x[5] -> b_sumd[28][28]`），下一轮加 1 级打拍即可冲击 >80 MHz |
| `u_post (subpixel_lrc_med_omni)` | `10,950` | `5,997` | `7` | `0` | `4.0` | 拆分 `W0/W1` 两级流水砍断原最差 WTA 路径；修复平局取小；LRC 与 5×5 中值改同步 1R1W BRAM |
| `u_ad (ad_census7_omni)` | `8,793` | `7,479` | `0` | `0` | `3.0` | 12 条行缓存打包为 2 块 48-bit 1R1W 同步 BRAM；修复无间隙连续帧 `pend_pix` 丢像素 |
| `u_obs (obstacle_5sector)` | `886` | `384` | `0` | `0` | `0.0` | 20-bit 饱和计数器彻底消除 720p `65536` 像素溢出漏报 |
| `u_remap_l / u_remap_r` | `328` | `70` | `0` | `14` | `32.0` | 双路双线性插值 + 压缩网格在线热更新 |
| `u_udp (udp_packet_framer)` | `250` | `264` | `0` | `0` | `0.5` | 新增 `1536B` 同步接收缓存，仅在 CRC-16 校验通过后批量提交 `lut_wr_en` |
| `u_sync (stereo_sync_align)` | `152` | `136` | `0` | `0` | `0.0` | 补齐 `skew_clks` 与 `href_seen` 强判据，杜绝消隐期假锁 |

- **原始 PDS 证据文件**：
  - 布线后时序报告：[championship_synth_wrap.rtr](file:///d:/FPGA/.sim_out/pds_v2_verify/prj_tasks/pnr_1/report_timing/championship_synth_wrap.rtr)
  - 综合报告：[championship_synth_wrap.snr](file:///d:/FPGA/.sim_out/pds_v2_verify/prj_tasks/syn_1/synthesize/championship_synth_wrap.snr)
  - 全流程日志：[flow.log](file:///d:/FPGA/.sim_out/pds_v2_verify/flow.log)

---

## 3. P0-② 7 项定向 RTL 反例回归全绿（`tb_review.v`）

| # | 反例缺陷 | 修复前 | 修复后实测（`run_rtl.ps1`） | 修改文件 |
|---|---|---|---|---|
| 1 | 720p 单扇区 65,536 危险像素计数溢出 | `DANGER=0`（漏报） | **`expected=2 got=2 valid=1`** | [obstacle_5sector.v](file:///d:/FPGA/fpga_sys/obstacle_5sector.v) |
| 2 | CCL 前置 15 噪点导致 4-bit 标签回卷至 0 | `x=0..39`（合并污染） | **`found=1 area=8 x=32..39`** | [ccl_3d_locator.v](file:///d:/FPGA/fpga_core/ccl_3d_locator.v) |
| 3 | 两帧 16×8 无间隙输入 AD 丢像素 | `205 / 256` | **`expected=256 got=256`** | [ad_census7_omni.v](file:///d:/FPGA/fpga_core/ad_census7_omni.v) |
| 4 | WTA 在 `d=1, 2` 平局与 Python 不一致 | RTL 取 `2` | **`expected=1 got=1`** | [subpixel_lrc_med_omni.v](file:///d:/FPGA/fpga_core/subpixel_lrc_med_omni.v) |
| 5 | 错 CRC 的 LUT 包提前写入活动 LUT | `writes=8` | **`errors=1 writes=0`** | [udp_packet_framer.v](file:///d:/FPGA/fpga_sys/udp_packet_framer.v) |
| 6 | VSYNC 相差 100 拍且无 HREF 仍报零锁 | `zero_lock=1` | **`zero_lock=0`** | [stereo_sync_align.v](file:///d:/FPGA/fpga_sys/stereo_sync_align.v) |
| 7 | CCL 四目标尾处理时延精确标定 | 文档误写 488 拍 | **实测 `972 cycles` (`9.72 us @ 100 MHz` / `18.0 us @ 54 MHz`)**，仍远优于 5 ms 指标 | [ccl_3d_locator.v](file:///d:/FPGA/fpga_core/ccl_3d_locator.v) |

同时，全仓 **13 / 13** `iverilog -g2001` Self-Checking Testbench（含 `tb_omnistereo_pg200` `1536/1536 0 error`、`tb_stereo_vision_top` `1536/1536 0 error`）全部 PASS，**39 / 39** RTL 文件 Lint `0 errors`。

---

## 4. P0-③ / P0-⑤ 软件协议、无泄漏盲测与双屏上位机整改

1. **压缩网格 LUT 边界外延修复**（[calib_and_lut.py](file:///d:/FPGA/sim_python/calib_and_lut.py)）：  
   720p 恒等映射边缘最大坐标误差从 `0.9375 px` 降至 **`0.0000 px`**（`(1278, 718) -> (1278.0, 718.0)`）。
2. **高速 C 底层 CRC-16 + UDP 行位图防假帧**（[udp_loopback_sim.py](file:///d:/FPGA/sim_python/udp_loopback_sim.py)、[workstation_3d.py](file:///d:/FPGA/host_pc/workstation_3d.py)）：  
   - `binascii.crc_hqx` 实测吞吐 **`315.53 MB/s`**（原 `1.01 MB/s`，提速 **312×**，轻松覆盖 720p30 净荷）。
   - 行位图去重后，重复发送第 0 行不再错误触发成帧（`packets=4, completed=0`）。
   - 720p 分片打包不再触发 MTU 断言。
3. **无真值泄漏正式盲测基准**（[honest_blind_benchmark.py](file:///d:/FPGA/sim_python/honest_blind_benchmark.py)）：  
   彻底禁用 `d_off` 提前补偿与真值高度分割阈值，统一 `d_off=0`、固定 `180×120×80 mm` 目标箱、严格按 **长/宽/高三轴分别达标** 判定，由纯观测深度 `median(Z)` 与标定外参 `(fx, B)` 自适应推导平面与网格参数（`estimate_blind_metrology_params`）：
   - `0.75 m` & `1.00 m`（三光照共 6 组）：**6 / 6 严格三轴全过**（误差 `0.06% ~ 2.05%`）；
   - `1.50 m` & `2.00 m`（`320×240` 低分辨率盲测）：消除原先 `189% ~ 282%` 爆炸，诚实稳定在 `0.17% ~ 7.89%`（总计 `6 / 12` 严格三轴通过，清晰指明远距离必须依赖 **640×480 / 720p 原生分辨率 + 真实基线标定** 才能稳定 <2%~3%）。
4. **双屏工业级前端 + 真实拍照扫描建模**（[command_center_server.py](file:///d:/FPGA/host_pc/command_center_server.py)）：  
   - **页面 1（`/monitor`，未来切至便携 HDMI 屏）**：纯黑 2×2 四分屏（左上左目 + 绿框、右上 Turbo 深度图、左下准星测距、右下 5 扇区雷达）[预览图](file:///d:/FPGA/docs/screen1_monitor_preview.png)。
   - **页面 2（`/`，PC 端 3D 建模工作站）**：Open3D 深灰工业风 3D 彩色点云 + 青色 OBB 长宽高标注，支持 **真实双目照片上传扫描→深度→3D 建模**、**COM9 盘古 200 实拍加载**、**`.PLY` 导出**，明确标注 `SIM / PHOTO_SCAN / LIVE_COM9 / LIVE_UDP` 真实来源且零虚假遥测 [预览图](file:///d:/FPGA/docs/screen2_3d_studio_preview.png)。

---

## 5. 下一步推进路线（严格按 P0-③ → P0-④ 执行）

1. **P0-③ 真机光学与基线标定（立即可做）**：实测双目 OV5640 物理基线 $B$（mm）与亚光棋盘格内参 $f_x, f_y$、左右 `VSYNC` 真实相位差。
2. **P0-④ 安全克隆 `01_code` 壳体合体上板（VGA@30fps D64）**：
   - 保持 `D:\FPGA\01_code\` 原封不动，新建 `D:\FPGA\pds_board_vga64\` 工程；
   - 保留 `01_code` 已验证的双 OV5640 SCCB 初始化（VGA `VTS=984`）、DDR3 IP、串口诊断与板级约束；
   - 接入 `GPLL`（`27 MHz -> 54 MHz` 核心时钟）+ 双路异步 FIFO + 公共时间戳配对 + 本轮已 PnR 通过的 `VGA D64` 深度引擎；
   - 补齐 `RTL8211F` 千兆网与 `MS7210` HDMI（共享 `G25` 复位管理），完成连续 10 分钟真机无错帧实测。
3. **P1 冲冠优化储备**：
   - 将 `ccl_3d_locator` 累加路径加 1 级流水寄存器，可快速将 `VGA D64` 布线后 `Fmax` 推向 `80+ MHz`；
   - 结合 `docs/arch_review/check_reverse.py` 已数学验证的 **180° 反扫融合 WTA（删除 `out_buf`）** 与 **2 折时间复用 SGM**，待真机 VGA30 稳跑后按真实基线需求升级 `720p D96/D128`。
