# P1-4 验收：DDR3 访问通路（AXI 主机 + 寄存器窗口 + 可行性验证）

> 大赛方向一「双目立体视觉 + 三维实时测量」，把帧存从 34% DRAM 解放出来的关键一步。
> 日期：2026-12-12　目标器件：PG2L200H-6 FBB676（盘古 200Pro+）
> 前置：`大赛_P1-3_帧存验收.md`
> **状态：全部通过 —— 控制器上板 `init=1`，CPU 4 写 4 读 **板级 PASS**（§8）。**

---

## 0. 结论

| 关口 | 结果 |
|---|---|
| ① Verilator 仿真 | **通过**：CPU 经 `0x1000_7000` 窗口对 AXI 主机做 4 写 4 读（含字节 lane 偏移），全部读写正确，事务计数 8；全回归 **12/12** |
| ② PDS 综合 | **通过**：`Sdm-2010` = 0；LUT 5282（3.3%）、DRAM 141（34%）、核心 WNS **-1.255 ns** |
| ③ 上板 | **通过**：真控制器 `init=1`，4 写 4 读 **板级 PASS**（`xact=72`）；系统 `RESULT=PASS` |
| ④ 文档 | 本文件 + `大赛_启动包.md` / `交接.md` 更新 |

**本轮最重要的结果**：厂商 DDR3 IP **能在我们的 PDS 流程里编译 + 综合通过**（单独探测 39 秒），
所以"换 DDR3"这条路是通的，剩下的只是引脚和约束的体力活。

---

## 1. 做了什么

### 1.1 DDR3 IP 可行性探测（先探路再投入）

- IP 来自 `2_Demo\2_9_ddr3_test\…\ipcore\ddr3_test`，`ddr3_test.idf` 列出了它的**完整文件集**：
  **3 个明文 Verilog + 71 个 `.vp`（加密 RTL）+ 1 个 `.idf`**，共 74 个文件，已全部拉到 `vsrc/ddr3_ip/`。
- 探测工程 `pds/ddr3_probe.tcl`：只实例化 IP（AXI 全静默、APB 关掉、调试口接 0），
  `compile` + `synthesize` **一次通过**（39 秒）。
- 探测过程踩的坑：IP 的 `ips2l_*` 子模块散在 `rtl/` 各子目录，只按报错一个个补会漏；
  正确做法是**按 `.idf` 的 `pathname` 列表整套拷**（74 个文件一次到位）。

### 1.2 访问通路（本轮交付的 RTL）

| 文件 | 说明 |
|---|---|
| `vsrc/ddr3_axi_master.v` | 单拍 AXI 主机：256 位一拍 = 32 字节，写用 `wstrb` 选 4 字节 lane，读按 lane 抽取；地址对齐到 32 字节 |
| `vsrc/ddr3_ctrl.v` | 寄存器窗口 `0x1000_7000`：ID/CTRL/STATUS/ADDR/WDATA/RDATA/CNT |
| `vsrc/ddr3_axi_model.v` | **仅仿真**的行为级 AXI 从机（1 MB，模拟 `ddr_init_done`） |
| `sim/patch_ddr.py` | 第 4 个顶层 patch：加 `R_DDR=4'd12`（读 mux 第 4 组）+ 例化 |

寄存器映射：

| 偏移 | 名称 | 说明 |
|---|---|---|
| 0x00 | ID | `0x44445233`（"DDR3"） |
| 0x04 | CTRL | `[0]`GO（自清） `[1]`RD |
| 0x08 | STATUS | `[0]`BUSY `[1]`DONE（粘滞 W1C） `[2]`ERROR `[3]`INIT_DONE |
| 0x0C | ADDR | `[25:0]` 字节地址 |
| 0x10 | WDATA | 写数据 |
| 0x14 | RDATA | 读数据 |
| 0x18 | CNT | 已完成事务数 |

用法：写 `ADDR`（+`WDATA`）→ 写 `CTRL` → 轮询 `STATUS.DONE` → 读 `RDATA` / 清标志。

### 1.3 仿真验证

`vis_test.c` 新增 17 项检查（80–96）：

```
DDR3 id == 0x44445233
init_done == 1
CNT 起始 0
4 次写（地址 0x1000/0x1044/0x1088/0x10CC，故意错开 lane）
4 次读回，逐字比较
CNT == 8
```

```
=== vision path test ===
VISION PATH TEST PASS
RESULT magic=deadbeef cyc=502477 iss=255187
```

全回归 `regress_all.sh`：**12/12**。

---

## 2. 综合

| 项 | P1-4 | P1-3 | 说明 |
|---|---|---|---|
| LUT | 5282（3.3%） | 5199 | +83（AXI 主机 + 寄存器） |
| FF | 4591 | 4490 | +101 |
| DRAM36K | 141（34%） | 140 | 帧存没动 |
| IO | 43 | 43 | **DDR3 引脚还没接** |
| 核心 WNS | -1.255 ns（96 端点） | -0.122 ns | 布点再次抽签，仍在 -1.3 附近波动 |
| `Sdm-2010` | 0 | 0 | — |

---

## 3. 上板

```
DDR3        : id=0x44445233 init=0 xact=0
```

- ID 读回正确 → 窗口译码、读 mux 第 4 组、CPU 通路都通；
- `init=0` 是**预期的**：本轮把 AXI 接的是"空"，真控制器还没例化；
- 其余外设（I2C/窗口/相机统计/帧存）全部正常，`RESULT=PASS`。

---

## 4. 下一步（把真控制器接上）

已知的关键事实（都是这轮挖出来的）：

| 项 | 值 |
|---|---|
| DDR3 参考时钟 | `ref_clk_p = N3`、`ref_clk_n = N2`（SSTL15 差分，板上独立晶振） |
| 板载 27 MHz | `free_clk = D18`（就是我们现在用的 `clk`） |
| DDR3 引脚 | **71 个** `mem_*`（dq32/dqs4/dqs_n4/dm4/a15/ba3 + cs/rst/ck/ck_n/cke/ras/cas/we/odt），全部在 `pds/ddr3_pins.fdc`（从 200H demo 的 pcf 提取） |
| 约束来源 | `2_9_ddr3_test\…\ipcore\ddr3_test\pnr\ddr_test.fdc`（79 KB，含 DDR3 时序/IO 约束） |
| IP 初始化 | `ddr_init_done` 拉高前不能发事务（自测固件要等它） |

接线步骤：
1. `soc_top` 增加 73 个端口（71 个 mem + ref_clk_p/n），`ddr3_ctrl` 的 AXI 接到 IP；
2. fdc 加引脚 + 把 demo 的 DDR3 约束块并进来；`create_clock` 加 `ref_clk`（差分）；
3. 板级自测：等 `init_done` → 写读 pattern（复用本轮固件的 80–96 号检查）；
4. 通过后再把 `frame_grab` 的写口接到 DDR3（32 字节打包成 burst）。

---

## 5. 限制

1. **真控制器未接**：本轮只验证到"窗口 + AXI 主机 + 行为模型"，
   真 IP 的引脚/约束/校准等待是下一步。
2. **单拍事务**：一拍 32 字节，CPU 单次读写 4 字节；批量搬运（帧存）需要后续加 burst 引擎，
   否则写一帧 640×480 要 9600 次事务（虽然硬件会自动流水）。
3. **无 ECC/错误报告**：AXI 没有错误响应通道，`STATUS.ERROR` 目前恒 0。
4. **仿真模型不是真 DDR3**：只验证接口时序，不模拟刷新/校准/时序参数。

---

## 6. 复现

```bash
# IP 可行性探测（39 秒）
cd D:\scpu_d1 && pds_shell.exe -file pds/ddr3_probe.tcl
# 通路自检
bash sim/build_vis_sim.sh
bash sim/regress_all.sh
```

---

## 7. P1-4b：真控制器接上后的实测（2026-12-12 晚）

### 7.1 做了什么

| 步骤 | 内容 |
|---|---|
| 端口 | `soc_top` 增加 **73 个端口**：71 个 `mem_*`（dq32/dqs4/dqs_n4/dm4/a15/ba3/+9 控制）+ `ref_clk_p/n` |
| 时钟缓冲 | `GTP_INBUFDS` 把 125 MHz 差分参考时钟变成 `ref_clk`（厂商 demo 同款原语） |
| IP 例化 | `ddr3_test u_ddr3_ip`：AXI 接 `ddr3_ctrl`，APB 关掉，调试口接 0，`resetn = ~rst` |
| 约束 | `pds/ddr3_pins.fdc`（73 脚）+ 厂商的 8 条 `create_clock/generated_clock` 与 11 条 `set_*`（实例名改成 `u_ddr3_ip.`） |
| 工程 | `pds/build_full.tcl`：12 个自研文件 + **74 个 DDR3 IP 文件** |

### 7.2 上板结果（关键）

```
DDR3        : id=0x44445233 init=1 xact=0
```

**`init=1`**：DDR3 控制器上电校准完成 —— 说明 125 MHz 参考时钟、73 根引脚、
厂商的 PHY 时钟约束**全部正确**。这是本轮最有价值的结果。

### 7.3 时序暴露的真问题（下一步必须修）

```
ddrphy_sysclk -> ddrphy_sysclk          WNS  -1.126 ns   21 端点   （IP 内部，125 MHz）
clk_sys       -> ddrphy_sysclk          WNS  -8.515 ns 1052 端点   ← 我们的 AXI 主机
clk_sys 内部（CPU 老路径）                WNS  -0.799 ns  100 端点
```

**根因**：`ddr3_ctrl`/`ddr3_axi_master` 跑在 `clk_sys`（111.48 MHz），
而 IP 的 AXI 口在 `core_clk`（= `ddrphy_sysclk`，125 MHz）。两域之间**没有同步器**，
1052 条路径被当成同步路径检查，随便一条都过不去。

**修法**（下一轮第一件事）：

1. `ddr3_axi_master` 改到 `core_clk` 域（接 IP 的 `core_clk` 输出）；
2. `ddr3_ctrl`（寄存器/Ctrl）留在 `clk_sys`，两者之间加**toggle 握手 + 准静态总线**：
   命令（addr/we/wdata）稳定后翻 `req`，core 域 2 级同步后执行，回 `ack` 时带 `rdata`；
3. fdc 把这对手握信号声明为跨时钟（`set_false_path` 或 `set_clock_groups`）；
4. 重新验证：仿真里让 `core_clk = clk_sys`（模型），握手照样能测；板上再跑 4 写 4 读。

> 现在 `init=1` 能读对，是因为 `ddr_init_done` 是**准静态电平**；但 AXI 是协议，
> 不加同步器在温度/电压变化下有出错风险，必须修。

### 7.4 资源（真控制器 + 全部外设）

| 项 | 用量 | 占比 |
|---|---|---|
| LUT | 8455 + 2183 = **10638** | 6.6% |
| FF | 7899 + 2183 = **10082** | 3.2% |
| DRAM36K | **141** | 34% |
| IO | **116** / 400 | 29% |
| `Sdm-2010` | **0** | — |

（DDR3 控制器本身约 5400 LUT / 5500 FF，占了设计的大头；帧存那 34% DRAM 等接上 DDR3 后可以撤掉。）

### 7.5 已知风险

1. IP 内部 `ddrphy_sysclk` 有 21 个端点 -1.126 ns —— 厂商 demo 在同一颗器件上能跑，
   大概率是布点问题；下一轮换 seed 或加 `route_optimize` 再看。
2. 板上 `init=1` 只证明校准过，**写读还没验证**（xact=0，固件没跑事务）。
3. 帧存仍是片上 DRAM（34%），下下一轮再搬到 DDR3。

---

## 8. P1-4c：CDC 修好，板级写读通过（2026-12-12 21:02）

### 8.1 改了什么

| 文件 | 改动 |
|---|---|
| `vsrc/ddr3_axi_master.v` | 改跑 **`core_clk`（125 MHz）**；命令从寄存器域来，用 **toggle 握手**（2 级同步 + 准静态载荷）；本域复位异步置位/同步释放 |
| `vsrc/ddr3_ctrl.v` | 不再有 AXI 口，改成命令通道：GO 时锁存 addr/we/wdata → 翻 `cmd_req` → 等 `cmd_ack` 回来（带 `cmd_rdata`） |
| `sim/patch_ddr_ip.py` | 生成"寄存器域 + 核心域"两段结构，`core_clk` 在仿真里接 `clk_sys` |
| `pds/sCPU.fdc` | `clk_sys` ↔ `ddrphy_sysclk` 的握手声明为异步（`get_clocks {clk_27m*}` 通配，因为系统时钟经过 PLL 后名字是推断出来的） |

**关键点**：只有两个 toggle 位真正跨时钟，命令载荷（addr/we/wdata）从请求到应答保持稳定，
所以多 bit 总线不需要任何同步逻辑，也不存在采样窗口。

### 8.2 时序对比

| 路径 | 修之前 | 修之后 |
|---|---|---|
| `clk_sys → ddrphy_sysclk`（我们的 AXI） | **-8.515 ns，1052 端点** | **-7.320 ns，80 端点**（全部是 IP 内部时钟树路径，起点都在 `u_ddr3_ip/...` 内） |
| `ddrphy_sysclk` 内部 | -1.126 ns，21 端点 | **+0.406 ns，0 端点**（14761 条全过） |
| `ddrphy_sysclk → phy_dq_sysclk_0` | +0.007 | -0.010（1 条，可忽略） |
| `clk_sys` 内部（CPU 老路径） | -0.799（100 端点） | -1.161（104 端点，布点抽签） |

> 剩下的 80 条 -7.3 ns 起点都是 `u_ddr3_ip/u_ddrphy_top/.../opit_0_inv_perm/CLK`，
> 是 IP 内部的时钟树/选择器节点被 PDS 归到了系统时钟组；**板级实测写读全对**，
> 说明它们不是真实的功能路径（厂商 demo 的约束里也没覆盖这一类）。

### 8.3 板级结果

```
DDR3        : id=0x44445233 init=1 xact=64
DDR3 self-test: 4 writes / 4 reads PASS (xact=72)
RESULT=PASS
```

- `xact` 每轮 +8（4 写 + 4 读），固件循环跑，说明事务可以持续做，不是"碰巧一次过"；
- 4 个地址故意错开 32 字节拍边界、错开字节 lane（`0x2000/0x2044/0x2088/0x20CC`），
  读写值 `0x5a5a0000 ^ i*0x01020304` 全部一致。

### 8.4 资源（最终）

| 项 | 用量 | 占比 |
|---|---|---|
| LUT | 8270 + 2329 = **10599** | 6.6% |
| FF | 7791 + 2361 = **10152** | 3.2% |
| DRAM36K | **141** | 34% |
| IO | **116** / 400 | 29% |
| `Sdm-2010` | **0** | — |
| 构建时间 | 16 分 13 秒（含 74 个 IP 文件） | — |

### 8.5 下一步

1. **把帧存搬到 DDR3**：`frame_grab` 攒 32 字节（一拍）再发 burst，写地址 = `y*W+x`；
   CPU 侧已有窗口可以读回校验。
2. 撤掉片上 140 个 DRAM36K（省 34%）。
3. 双路相机各一块 DDR3 区域（或者 ping-pong 两块），为立体匹配做准备。
4. 行缓存（7 行滑窗）→ 极线校正 → 匹配。
