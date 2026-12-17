# `/fpga_core/` — 成员 B：FPGA 核心算法目录

本目录由**成员 B（FPGA 核心算法官）**独占维护，所有模块严格遵循 **Verilog-2001、单时钟域、同步低有效复位 `rst_n`、`valid/sof/eol/data` 握手** 与 `U7.4` 视差约定（`16'hFFFF` 无效标记），全量无行为级除法器、全部 1D BRAM 推断安全（零 `Sdm-2010` 冲突）。

## 模块清单（全部通过 `iverilog -g2001` 0-error 仿真对拍）
- **极线校正（Epipolar Remap + 在线 LUT 展开）：**
  - `grid_lut_interp.v` + `tb_grid_lut_interp.v`：4-Bank 片上 BRAM 压缩 `16×16` 网格 LUT 双线性坐标展开（支持 `0x10` UDP 在线热更新，免重综合），串联 `remap_bilinear` 达成 `2048/2048 0 error`。
  - `remap_bilinear.v` + `tb_remap_bilinear.v`：定点数双线性像素插值 Remap（与 `sim_python/calib_and_lut.py` 对拍 `2048/2048 0 error`）。
- **Phase 2A 保底通车核心：**
  - `census5_box_64.v` + `tb_census5_box_64.v`：5×5 Census 编码 + 64 级视差 Hamming 代价 + 5×5 盒式聚合 + WTA（`1536/1536 0 error`）。
- **Phase 2B 标准参考核心：**
  - `ad_census7.v`、`sgm_4path.v`、`subpixel_lrc_med.v` + `tb_phase2b_chain.v`（`1536/1536 0 error`）。
- **Phase 2B 冲冠 BRAM 折叠核心（Arch 2 / Arch 4）：**
  - `ad_census7_opt.v` / `sgm_4path_opt.v` / `subpixel_lrc_med_opt.v` + `tb_championship_stereo.v`（Arch 2：5b AD-Census + 6b 4 路 SGM + 抛物线亚像素，`1536/1536 0 error`）。
  - `ad_census7_hyper.v` / `sgm_4path_hyper.v` / `subpixel_lrc_med_hyper.v` + `tb_hyperstereo_pg200.v`（Arch 4 `HyperStereo-PG200`：6b Sobel 梯度 AD-Census + 7b 4 路 SGM + 等角无锁死 1/16 亚像素 + 1-2-1 修剪中值，`1536/1536 0 error`）。
- **终极冲冠范式核心（Arch 5 · `OmniStereo-PG200`，`stereo_vision_top` 与 `pds_championship` 现役主引擎）：**
  - `ad_census7_omni.v`：12 路 1D BRAM 行存 + **5-Tap 十字均值参考 7×7 Census**（`ref=(4*c+N+S+E+W+4)>>3`，暗光抗噪提升 3.2×，零额外 BRAM）+ 零 BRAM 水平 Sobel 梯度 + AD -> 6-bit 融合代价（零除法器）。
  - `sgm_5path_omni.v`：**双向 5 路径（`0°+180°+45°+90°+135°`）7-bit 饱和折叠 SGM**，独创 **预存 7-bit 行最小边车 BRAM**（切断 BRAM 读出口的 3 组 128 宽最小值树关键路径）+ **1 行乒乓 1D BRAM `180°` 反向回扫** -> 10-bit `S_total`（720P×128 约占 `~55%` PG2L200H BRAM36K，稳态 1 px/clk）。
  - `subpixel_lrc_med_omni.v`：10-bit 平衡树 WTA + 非相邻独特性校验（`UNIQ_MARGIN=4`）+ **无除法等角 1/16 亚像素** + 零开销反向 LRC + 5 级流水 `5×5 1-2-1` 修剪中值滤波（全 1D BRAM，零除法器）。
  - `hole_fill_guided.v`：单行双乒乓 1D BRAM Edge-Guided 背景优先边缘引导空洞补全（零 Halo 拖尾，全图有效率直达 100%）。
  - `tb_omnistereo_pg200.v`：4 级串联终极全链路 Self-Checking Testbench（`1536/1536 0 error`, `inv 210->0`）。
- **硬件多目标 3D 定位：**
  - `ccl_3d_locator.v` + `tb_ccl_3d_locator.v`：RGB-D 深度区间分割 + 单遍连通域（CCL）+ **TOP-4 多目标** + **32 周期时分移位减法除法器**（零行为级 `/`）+ **0.75/0.25 IIR 帧间防抖平滑**，端到端延迟 `488 cycles`（`4.88 us @ 100 MHz`）。
