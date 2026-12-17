# P1-7 验收：双目 → DDR3 ping-pong 帧缓冲

> 大赛方向一「双目立体视觉 + 三维实时测量」。
> 日期：2026-12-12　目标器件：PG2L200H-6 FBB676（盘古 200Pro+）
> 前置：`大赛_P1-6_撤影子帧存验收.md`

---

## 0. 结论

| 关口 | 结果 |
|---|---|
| ① Verilator 仿真 | **通过**：两路相机各自打包 → 各自的异步 FIFO → 共用一个 DDR3 写引擎；**4 个缓冲（2 路 × ping-pong）的帧字节全部读回校验通过**；回归 **12/12** |
| ② PDS 综合 | **通过**：LUT 10787（6.8%）、DRAM 13（4%）、IO 116（29%）、`Sdm-2010`=0 |
| ③ 上板 | **通过**：`beats=0`（无相机）、`init=1`、DDR3 自测 PASS |
| ④ 文档 | 本文件 + `大赛_启动包.md` / `交接.md` |

---

## 1. 结构

```
cam1 DVP ─► dvp_rx1 ─► frame_grab1 ─► cdc_fifo1 ─┐
                                                  ├─► ddr3_core ─► DDR3
cam2 DVP ─► dvp_rx2 ─► frame_grab2 ─► cdc_fifo2 ─┘   (core_clk 125 MHz)
                                                      ▲
                          ddr3_ctrl (clk_sys) ────────┘  CPU 访问，最高优先
```

**仲裁**：CPU > 两路帧流（轮询）。一拍约 10 个时钟，一帧 9600 拍 ≈ 0.3 ms，
帧周期 33 ms，余量约 100 倍。

**内存布局**（字节地址）：

| 相机 | buffer 0 | buffer 1 |
|---|---|---|
| cam1 | `0x000000` | `0x100000` |
| cam2 | `0x200000` | `0x300000` |

`buf_sel` 是拍里的最高位（`wr_data[271]`），抓取器在每帧开始时翻转，
所以匹配器可以读上一帧、同时写下一帧。

---

## 2. 这轮抓到的两个 bug（都很有代表性）

### 2.1 cam2 的拍流根本没接上（静默失败）

给 `stereo_front` 加 cam2 的拍流端口时，patch 脚本里做的是字符串替换，
**替换没匹配上也不会报错**，结果 `soc_top` 里只连了 `.beat_wen`，
没有 `.beat2_*`。表现：cam2 帧计数正常（`dvp_rx` 在跑），但 DDR3 里 0x200000 全是 0。

**修法**：patch 脚本的替换全部加 `assert`（找不到锚点就报错退出）。
**教训**：代码生成脚本必须"断言式"，不能静默跳过。

### 2.2 cam1 的拍宽还是 271 位（差一位，最隐蔽）

`frame_grab` 的拍从 271 位（chunk+data）扩到 272 位（buf_sel+chunk+data）时，
cam2 的端口是我新写的（272 位正确），**cam1 的老端口 `beat_wdata [270:0]` 忘了改**。
结果 cam1 的 `buf_sel` 被截掉，永远写 buffer 0，buffer 1 全 0。

**怎么定位的**：把"每个 buffer 前 32 个 chunk 起始字节里非零的个数"打出来：

```
INFO ping-pong buffer 1: cam1 0/32, cam2 32/32 chunk starts non zero
```

cam2 正常、cam1 全 0 —— 同一个模块的两个实例一个对一个错，
立刻说明问题在**连接**（宽度）而不是公共逻辑。这类"单侧异常"是最有效的诊断信号。

---

## 3. 仿真验证

| 编号 | 检查 |
|---|---|
| 97–99 | cam1 buffer 0 三个字节 = `x^y` |
| 103–104 | cam2 buffer 0 两个字节 = `(x^y)+0x40` |
| 106–107 | cam1 buffer 1 两个字节 = `x^y` |
| 108–109 | cam2 buffer 1 两个字节 = `(x^y)+0x40` |

```
=== vision path test ===
VISION PATH TEST PASS
RESULT magic=deadbeef cyc=523043 iss=265579
```

全回归 `regress_all.sh`：**12/12**。

---

## 4. 综合 & 上板

| 项 | P1-7 | P1-6 |
|---|---|---|
| LUT | 8038 + 2749 = **10787**（6.8%） | 10379 |
| FF | 8921 + 2627 = **11548** | 10944 |
| DRAM36K | 13（4%） | 12 |
| IO | 116（29%） | 116 |
| `Sdm-2010` | 0 | 0 |

```
frame grab  : sum=0 bytes=0 beats=0
DDR3        : id=0x44445233 init=1 xact=64
DDR3 self-test: 4 writes / 4 reads PASS (xact=72)
RESULT=PASS
```

---

## 5. 限制 / 下一步

1. **两路帧存各 1 MB 的 ping-pong 区**（共 4 MB），真实 DDR3 有几百 MB，够用很久；
   将来要存视差图/点云再加区域。
2. **帧同步**：现在两路各自写各自的区，`SYNC_ERR` 只统计帧计数差；真正的双目匹配
   需要"同一时刻"的两帧，等相机到货后用 `VSYNC` 对齐（或软件选帧）。
3. **下一步**：7 行行缓存（从 DDR3 顺序读两路灰度行）→ 极线校正（LUT+双线性）→
   Census 7×7 + 4 路径聚合 + WTA + 亚像素 + 左右一致性。
4. **相机到货后**：先量 PCLK/极性，再确认两路曝光/增益一致（AEC/AGC 会破坏匹配）。

---

## 6. 复现

```bash
bash sim/build_vis_sim.sh
bash sim/regress_all.sh
cd D:\scpu_d1 && pds_shell.exe -file pds/build_full.tcl   # 16 分钟
```
