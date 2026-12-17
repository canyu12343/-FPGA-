# 比赛相关 —— 方向一新增代码

第 11 届「紫光同创杯」企业命题方向一：**基于 FPGA 的双目立体视觉 + 三维实时测量系统**。
CPU 来自 [`../sCPU/`](../sCPU/)，本目录是围绕它新增的视觉/存储/寄存器窗口部分。

## 结构

| 目录 | 内容 |
|---|---|
| `rtl/` | `soc_top.v`（最终 SoC，含 CPU + I2C + 视觉窗口 + 双目采集 + 帧存 + 行缓存）、`i2c_master.v`、`vis_regs.v`、`dvp_rx.v`、`stereo_front.v`、`frame_grab.v`、`cdc_fifo.v`、`ddr3_core.v`、`ddr3_ctrl.v`、`line_buf7.v`、`row_fetch.v`、`ddr3_axi_model.v`（仿真用） |
| `rtl/stages/` | `soc_top` 的逐级快照，`sim/patch_*.py` 就是按这个链条生成的 |
| `ip_ddr3/` | 厂商 DDR3 控制器 IP（74 个文件，来源见 `ip_ddr3/SOURCE.txt`） |
| `constraints/` | `sCPU.fdc`（系统时钟 + 相机 + DDR3 引脚与时钟约束）、`ddr3_pins.fdc`（73 个 DDR3 引脚） |
| `pds/` | `build_full.tcl`（完整构建）、`build_cam.tcl` / `build_vis.tcl` / `build_i2c.tcl`（分级构建）、`ddr3_probe.tcl`（IP 可行性探测）、`prog_*.tcl`（下载） |
| `sim/` | 测试平台（`tb_i2c.v` / `tb_dv.v`）、行为模型（相机 `dvp_cam_model.v`、I2C 从机、DDR3 AXI 从机 `ddr3_axi_model.v`）、固件（`i2c_test.c` / `vis_test.c` / `cam_cfg_test.c`）、OV5640 配置表生成器、`patch_*.py`（RTL 生成链）、`build_*.sh` / `regress_all.sh` |
| `docs/` | 逐项验收记录 `大赛_P1-1` … `大赛_P1-8`、启动包 |
| `release/` | 比特流 `soc_full_ddr3.sbit`、上板日志、时序报告 |

## RTL 生成链（不要手改 `soc_top.v`）

```bash
python3 sim/patch_i2c.py rtl/stages/soc_top_base.v rtl/stages/soc_top_i2c.v
python3 sim/patch_vis.py rtl/stages/soc_top_i2c.v rtl/stages/soc_top_vis.v
python3 sim/patch_cam.py rtl/stages/soc_top_vis.v rtl/stages/soc_top_cam.v
python3 sim/patch_ddr.py rtl/stages/soc_top_cam.v rtl/soc_top.v
```

四个 patch 脚本都是**断言式**的：锚点找不到就报错退出（这是 P1-7 踩过坑之后加的）。

## 地址映射

| 窗口 | 基址 | 内容 |
|---|---|---|
| UART | `0x2000_0000` | 串口 |
| I2C/SCCB | `0x1000_5000` | 双相机配置（7 个寄存器） |
| 视觉窗口 | `0x1000_6000` | ID/配置/ROI/统计/帧校验和/帧拍数/行缓存（0x00–0x94） |
| DDR3 存储 | `0x1000_7000` | ID/CTRL/STATUS/ADDR/WDATA/RDATA/CNT |
| DDR3 帧数据 | 物理地址 | cam1: `0x000000`/`0x100000`，cam2: `0x200000`/`0x300000`（ping-pong，各 1 MB） |

## 复现

```bash
# 视觉/DDR3 全链路仿真（相机模型 + DDR3 行为模型）
bash sim/build_vis_sim.sh

# 全回归 12 项
bash sim/regress_all.sh

# OV5640 配置表重新生成
python3 sim/ov5640_cfg.py <reg_config.v> <app_guide.txt> sim/ov5640_regs.h

# 综合（Windows，约 16 分钟）
pds_shell.exe -file pds/build_full.tcl
```

## 状态

| 功能 | 状态 |
|---|---|
| 双相机 SCCB 配置（257 项，640×480@30 RGB565） | ✅ 仿真通过（相机未到货） |
| DVP 采集 + 帧/行/像素统计 + 双目同步误差 | ✅ 上板通过 |
| DDR3 控制器（125 MHz 参考时钟，`init=1`）+ CPU 读写 | ✅ 上板通过 |
| 双目 → DDR3 ping-pong（4 个缓冲，32 字节拍） | ✅ 仿真通过 |
| 7 行行缓存 | ⚠️ `line_buf7` 单元测试通过；`row_fetch` 仍有 bug，详见 `docs/大赛_P1-8_行缓存WIP.md` |
| 极线校正 / Census 匹配 / 深度图 / 点云 | 未开始 |

**注意**：相机硬件未到货，所有相机路径只有仿真证据；上板验证的都是与相机无关的部分
（寄存器窗口、DDR3 控制器、CPU 通路）。
