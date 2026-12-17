# P1-1 验收：DVP 双路采集前端（OV5640 ×2 → 寄存器窗口）

> 大赛方向一「双目立体视觉 + 三维实时测量」，软核 P0 之后的第一个 FPGA 侧模块。
> 日期：2026-12-12　目标器件：PG2L200H-6 FBB676（盘古 200Pro+）
> 前置：`大赛_P0-1_I2C验收.md`、`大赛_P0-2_寄存器窗口验收.md`
> **注意：相机模块还没到手**，本轮采集逻辑用行为级 OV5640 模型验证；
> 上板只验证「接上引脚后系统无回归 + 无相机时读数正确」。

---

## 0. 结论

| 关口 | 结果 |
|---|---|
| ① Verilator 仿真 | **通过**：相机模型出完整 64×32 帧，窗口读到 `lines=32 / pixels=2048 / cam2≥1 / sync_err=0`，DONE 粘滞 + W1C 正确；全回归 **12/12** |
| ② PDS 综合（111.48 MHz + 2 路 pclk） | **通过**：`Sdm-2010` = **0**；核心内部 WNS **-1.157 ns**（CPU 老路径，TNS -57.2），pclk 域 **+34.5 / +37.3 ns**（0 失败） |
| ③ 上板验证 | **通过（无相机条件）**：PRESENT=1、cam1=cam2=0、窗口/START 计数/I2C 全部正常，RESULT=PASS |
| ④ 文档 | 本文件 + `大赛_启动包.md` / `交接.md` / `软核升级记录.md` 更新 |

---

## 1. 交付物

| 文件 | 说明 |
|---|---|
| `D:\scpu_d1\vsrc\dvp_rx.v` | 单路 DVP 接收（pclk 域）：VSYNC 上升沿起帧、HREF 取数、行/像素/帧统计 |
| `D:\scpu_d1\vsrc\stereo_front.v` | 双路接收 + 每个 pclk 域独立复位 + 跨时钟（toggle + 准静态总线）+ 双目同步误差计数 |
| `D:\scpu_d1\vsrc\soc_top_vis.v` | P0-2 阶段顶层（只读输入） |
| `D:\scpu_d1\vsrc\soc_top.v` | 由 `patch_cam.py` 生成：+ 24 个 DVP 引脚 + 前端例化 + 窗口接真数据 |
| `sim/patch_cam.py` | 第 3 个顶层 patch（base → i2c → vis → cam） |
| `sim/dvp_cam_model.v` | 行为级 OV5640：PCLK=clk/2、VSYNC/HREF/数据、帧长可配（默认 64×32） |
| `sim/tb_i2c.v` | 外设 testbench：+ 两个相机模型（`+define+CAM_MODEL` 时启用） |
| `sim/vis_test.c` | 自检升级：配置读写 + **帧统计/粘滞标志/双相机/同步误差** |
| `D:\scpu_d1\pds\build_cam.tcl` | PDS 工程（+ dvp_rx / stereo_front） |
| `D:\scpu_d1\pds\sCPU.fdc` | + 24 个 DVP 引脚（输入带上拉）、两路 pclk 时钟、异步时钟组 |

生成链（RTL 仍然一行不手改）：

```bash
python3 sim/patch_i2c.py vsrc/soc_top_base.v vsrc/soc_top_i2c.v   # P0-1
python3 sim/patch_vis.py vsrc/soc_top_i2c.v   vsrc/soc_top_vis.v   # P0-2
python3 sim/patch_cam.py vsrc/soc_top_vis.v    vsrc/soc_top.v      # P1-1（本轮）
```

---

## 2. 结构

```
cam1_pclk ──► dvp_rx (pclk1 域) ──帧统计──┐
                                            ├─ toggle 同步 + 准静态总线 ─┐
cam2_pclk ──► dvp_rx (pclk2 域) ──帧计数──┘                              │
                                                                          ▼
                                        vis_regs (0x1000_6000) ◄── CPU (dbus)
```

- **每路一个 pclk 域**：`dvp_rx` 完全工作在相机像素时钟下，只做计数/统计，不跨域组合逻辑。
- **复位**：每个 pclk 域一个「异步置位、同步释放」复位同步器；没有相机（无 pclk）时接收器
  一直停在复位，读数保持 0 —— 这正是板上无相机时想要的行为。
- **跨时钟**：帧完成时把统计量写进影子寄存器并翻转 `frame_tog`；clk_sys 侧 2 级同步后
  在跳变沿采样。帧周期（33 ms）远大于同步延迟，总线是准静态的，属于标准安全用法。
- **双目同步**：cam1 每完成一帧，就比较两路帧计数，差超过 1 记一次 `SYNC_ERR`；
  这个指标直接对应赛题「双目同步采集」的验证。
- **相机复位**：`cam1_reset/cam2_reset` 由 20 位上电计数器产生，FPGA 配置后拉低约 9.4 ms。

---

## 3. 寄存器变化（窗口仍是 `0x1000_6000`）

| 偏移 | 名称 | 变化 |
|---|---|---|
| 0x40 | STATUS | `[8]`PRESENT 现在**恒为 1**（视觉前端已例化）；`[1]`DONE 由相机帧驱动 |
| 0x44 | FRAME_CNT | **活了**：cam1 完成帧数 |
| 0x54 | PIX_CNT | **活了**：上一帧像素数 |
| 0x58 | LINE_CNT | **活了**：上一帧行数 |
| 0x60 | CAM2_FRAME | **新增**：cam2 完成帧数 |
| 0x64 | SYNC_ERR | **新增**：双目同步误差计数 |
| 0x48/0x4C/0x50 | DISP0/DEPTH0/INVALID | 仍然 0（立体匹配还没做） |

---

## 4. 仿真验证

### 4.1 相机模型

`sim/dvp_cam_model.v`：PCLK = clk/2，一帧 64×32、行消隐 8、场消隐 4，数据为
`(x[7:0] ^ y[3:0]) + SEED`。VSYNC 在消隐期为高（上升沿 = 帧边界），HREF 在有效像素期为高。
两路 SEED 不同（0x00 / 0x40），便于区分。

### 4.2 自检覆盖（`sim/vis_test.c`）

在原有窗口测试（ID/默认值/scratch/9 个配置寄存器/START 计数/只读保护/与 I2C 不串扰）之上新增：

| 编号 | 检查 |
|---|---|
| 50 | STATUS.PRESENT = 1 |
| 51–53 | 等 2 帧后：`LINE_CNT=32`、`PIX_CNT=64×32=2048` |
| 54–55 | DONE 由帧置位（粘滞），写 1 清零（W1C） |
| 56 | cam2 自己的帧计数 ≥1（两路独立 pclk 域都在跑） |
| 57 | `SYNC_ERR = 0`（两路帧数同步） |
| 58–60 | DISP0/DEPTH0/INVALID 仍为 0（匹配器未做） |

结果：

```
=== vision path test ===
VISION PATH TEST PASS
RESULT magic=deadbeef cyc=493499 iss=246477
```

### 4.3 全回归（`bash sim/regress_all.sh`）

```
muldiv PASS / trap PASS / lane1 PASS / misalign2 PASS / lane1_alu PASS
uart4 PASS / lb PASS / strlen PASS / irq PASS / coremark PASS
i2c PASS / vis PASS
== summary: 12 pass, 0 fail ==
```

---

## 5. 综合

`pds/build_cam.tcl`：PG2L200H-6 FBB676，`synthesize -ads -fanout_guide 32`，`place -gplace_seed 2`。

### 5.1 时序

| 时钟/路径 | 目标 | Slack |
|---|---|---|
| 核心 `clk_27m → clk_27m`（PLL 111.48 MHz） | 8.97 ns | **-1.157 ns**（TNS -57.2，139/16509 端点，仍是 CPU 的 `e1_a→ALU`） |
| `cam1_pclk → cam1_pclk` | 40 ns | **+34.51 ns**（0 失败，306 端点） |
| `cam2_pclk → cam2_pclk` | 40 ns | **+37.35 ns**（0 失败，66 端点） |
| hold（核心） | — | **+0.051 ns，0 失败** |
| I/O（led/uart_tx） | — | 9 条 -18.8 ns，历次相同的假违例 |

**CDC 约束的坑**：PDS 的 `set_clock_groups` / `set_false_path -to [get_clocks {clk_27m}]`
**匹配不到 PLL 生成时钟**（`clk_27m|u_pll/..._Inferred`，它是解析约束之后才推断出来的），
所以一开始 `cam1_pclk → 核心` 报了 99 条 -5.5 ns 的假违例。最后按"pclk 域整体是 CDC 孤岛"
处理（`set_false_path -from/-to [get_clocks {cam1_pclk}]`），这类路径才干净。
pclk 域内部的时序在改为整体排除**之前**那次构建里确认过（+34.5/+37.3 ns）。

### 5.2 Sdm-2010

`grep -c 'Sdm-2010'` = **0**。

### 5.3 资源 / 功耗

| 资源 | P1-1（本轮） | P0-2（上一轮） | 增量 |
|---|---|---|---|
| LUT (CLMA+CLMS) | 3206 + 1147 = **4353** (2.7%) | 3970 | +383 |
| FF | 3189 + 956 = **4145** (1.3%) | 3787 | +358 |
| DRM 36K/18K | **13** (3.1%) | 13 | 0 |
| IO | **43** / 400 (11%) | 19 | +24（两路 DVP） |
| 功耗 (Typical 25 ℃) | **0.857 W**（静态 0.598） | 0.840 W | +0.017 |

两路 DVP 前端约 380 LUT / 360 FF，几乎不花 BRAM（还没有帧存）。

---

## 6. 上板（无相机条件）

- 比特流：`D:\scpu_d1\cam_112m.sbit`（ROM 内是 `vis_board.hex`）
- 烧录：`cdt_js.exe -port 65510` + `cdt_cfg.exe -ip 127.0.0.1 -port 65510 -file pds/prog_cam.tcl`
- 串口：COM14 @115200

### 6.1 串口输出

```
===================================
 Vision path (P0-2 window + P1-1 DVP)
 base 0x10006000
===================================
ID          = 0x56495331
power-on cfg: disp=63 win=7 thresh=0x00000800 img=640x480
scratch     : 0xa5a55a5a 0x12345678  ok
cfg written : disp=48 win=11 thresh=0x00000f00 roi=(16,8)-(624,472)
start count = 16 (+2 this pass)
status      = 0x00000100  (vision front end present)
cam frames  : cam1=0 cam2=0 lines=0 pixels=0 sync_err=0
matcher     : disp0=0 depth0=0 invalid=0
RESULT=PASS
```

### 6.2 解读

- **`status = 0x00000100`**：bit8 PRESENT=1，说明视觉前端已经例化；BUSY/DONE=0。
- **`cam1=0 cam2=0 lines=0 pixels=0`**：相机没插，两路 pclk 被内部上拉保持静态，
  接收器停在复位、不计数 —— 这正是"无相机"时该有的读数（如果浮空乱跳才说明引脚有问题）。
- **`power-on cfg` / scratch / cfg written / start count`**：和 P0-2 一样全部正确，
  说明加了 24 个 DVP 引脚和前端逻辑之后，软核侧通路没有任何回归。
- 板测固件每 0.5 s 重复打印，报告存在 `D:/scpu_d1/uart_cam.txt`。

---

## 7. 限制 / 硬件到位后要做的

1. **没有帧存**：像素只被计数，没有写 DDR3；下一轮做「行缓存 + DDR3 帧存 + 抓取一帧」。
2. **XCLK 未确认**：OV5640 模块通常需要 FPGA 提供 24 MHz XCLK。双目模块如果带晶振就不用管；
   若不带，需要加一路时钟输出（PDS 的 PLL 再分一路或直接 27 MHz 分频），并用示波器确认。
3. **相机复位时序**：现在只有 9.4 ms 上电复位；真实 OV5640 要求 XCLK 稳定后再释放复位，
   硬件到了要按模块手册确认（可能要改成软件可控）。
4. **极性**：VSYNC 高=消隐、HREF 高=有效，是照厂商例程写的；真相机到手后先用 ILA/逻辑分析仪
   抓一帧确认，必要时改 `dvp_rx` 的边沿判定。
5. **双目真正同步**：两路现在是自由运行，靠 `SYNC_ERR` 统计漂移；要做「主从触发」得让
   cam2 跟随 cam1 的帧同步（FSIN 或软件同时复位），赛题的「同步采集」分要靠这个。

---

## 8. 复现命令

```bash
python3 sim/patch_i2c.py vsrc/soc_top_base.v vsrc/soc_top_i2c.v
python3 sim/patch_vis.py vsrc/soc_top_i2c.v   vsrc/soc_top_vis.v
python3 sim/patch_cam.py vsrc/soc_top_vis.v    vsrc/soc_top.v

bash sim/build_vis_sim.sh     # 含相机模型的 SoC 自检
bash sim/regress_all.sh       # 12 项全回归

cd D:\scpu_d1 && pds_shell.exe -file pds/build_cam.tcl
```
