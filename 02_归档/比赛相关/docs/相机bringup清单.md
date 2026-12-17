# 相机 bring-up 清单（拿到实物当晚照这个顺序走）

> 2026-12-15 准备。板上固件 `vis_board.hex` 已包含本清单第 1 步的全部内容。

## 0. 拿到实物先看三件事

1. **模组上有没有 24 MHz 晶振**（小银色晶振/振荡器）。
   没有的话 FPGA 必须给它 XCLK —— 当前约束里**没有 XCLK 输出脚**，需要先加一个引脚并改约束。
2. **排线/转接板是否和 FDC 一致**（MES-FMC-LPC-IO J2）：
   - cam1: data[7:0] T14 U20 Y26 W25 T15 Y21 V18 V14，pclk Y22，href W18，vsync Y23，reset T20
   - cam2: data[7:0] V21 U26 U25 V19 AB25 AA23 T17 T18，pclk U21，href W23，vsync V23，reset Y20
   - SCCB: bus1 SCL=W21 / SDA=W19(?), bus2 SCL/SDA 见 FDC 的 i2c_scl[2]/sda[2]
3. **供电 3.3V**、排线方向（金手指朝哪面）。

## 1. 上电看串口（115200 COM14）

固件会打印：

```
bring-up: SCCB bus1=ACK bus2=ACK
chip id 1: 0x5640
chip id 2: 0x5640
cfg write: cam1 errs=0 cam2 errs=0
...
cam frames  : cam1=N cam2=N lines=480 pixels=307200 sync_err=0
frame grab  : sum=S bytes=B beats=B
DDR3 self-test: ... PASS
matcher self-test: disparity 5 -> 14/16 correct
RESULT=PASS
```

对照：

| 现象 | 判断 | 下一步 |
|---|---|---|
| `SCCB=NACK` | I2C 不通 | 查排线/供电/上拉；示波器看 SCL 波形；确认地址 0x78 |
| `chip id != 0x5640` | SCCB 通但芯片不对 | 读 0x300A/0x300B 看回什么；可能是 OV5640 变体/上电时序（reset 需 ≥1ms，我们 4.7ms 够了） |
| ACCK、ID 对，但 `frames=0 lines=0` | 没有 PCLK 或没有 VSYNC | 示波器看 PCLK（应为 56 MHz）、VSYNC；没 PCLK → XCLK 问题（模组没晶振） |
| `lines≠480` 或 `pixels≠307200` | 分辨率/格式不对 | 检查 cfg 写是否生效（读回 0x3808/0x3809 应为 0x02/0x80）；RGB565 每像素 2 字节已在前端做了抽取 |
| `pixels=1280×480` | 字节抽取没生效 | 检查 dvp_rx 的 half 逻辑是否被综合掉 |
| `sync_err>0` | VSYNC 极性/毛刺 | 看极性（VSYNC 上升沿开始新帧，高电平在消隐期） |
| frames 正常但 `sum/bytes/beats=0` | 帧抓取到 DDR3 的路径 | 看 `st_grab_bytes`、beats 计数、FIFO 满标志 |

## 2. 看到帧之后

1. 读 DDR3 几个字节（固件有 `ddr3_byte`），确认真实图像不是全 0/全 FF。
2. 两颗相机都通后，触发匹配器（`MATCH_CTRL`）看真实双目对的视差图。
3. 再谈 HDMI 显示（见下）。

## 3. HDMI（屏幕）

已查清：
- 板上 TX 芯片 = **MS7210/MS7200**，I2C 总线 0（K22/K23），设备地址 0xB2。
- 引脚：pix_clk T24，vs R21，hs R20，de N19，R/G/B 各 8 位（R: N21 L23 L22 L25 L24 K26 K25 P16；G: T25 P25 R25 P24 P23 N24 N23 N22；B: P19 P21 P20 M22 M21 N18 R22 T22），rstn G25，hdmi_int_led E18。
- 厂家 demo 用 **720p（1280×720@60，74.25 MHz 像素时钟）**，初始化表在 vendor demo 的 `source/hdmi/ms7210_ctl.v`（~60 条，16 位地址）。
- 需要新做：74.25 MHz 的 PLL 输出 + 视频时序发生器 + 从 DDR3 读图（或先测试色条）+ 约束 + MS7210 初始化（走固件 I2C 或 RTL 状态机）。

**建议**：先把相机跑通，再做 HDMI；HDMI 单独一轮（预计 1–2 天）。
