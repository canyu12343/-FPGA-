# sCPU —— 自研 RV32IM 软核（原始工程快照）

这是比赛系统的 CPU 部分，本身是独立的软核工程。

## 指标

| 项 | 值 |
|---|---|
| ISA | RV32IM（含乘除法） |
| 主频 | 111.48 MHz（PLL：27 MHz × 7.75 / 1.875） |
| CoreMark | **98.07**（RESULT=PASS，与升级前逐字节一致） |
| 流水线 | 5 级，带分支预测（BTB + 返回栈）与数据前递 |
| 实测 | 上板运行 CoreMark 通过（`D:\scpu_d1\` 下留有历史比特流） |

## 目录

| 目录 | 内容 |
|---|---|
| `rtl/` | `cpu_core.v`（核心）、`soc_top_base.v`（加 I2C/视觉窗口之前的 SoC 基线）、`uart.v`、`gpio.v`、`pll45_ip.v` |
| `sim/` | `tb_top.v`（通用测试平台）、各种波形/性能/追踪用测试平台、`main*.cpp`（Verilator 驱动）、CPU 相关的 RTL patch 生成脚本（`patch_s_*.py`、`patch_dual_*.py` 等）、构建与检查脚本 |
| `test/` | `start.s` / `test.ld` / `bin2hex.py` 固件构建三件套；定向测试（乘除、陷阱、非对齐、UART、Load/Store、strlen、中断）与 CoreMark 源码 |
| `pds/` | 软核时期的综合/下载脚本 |
| `docs/` | `软核升级记录.md`：双发射、BTB、前递等历次升级的数据与结论 |

## 怎么用

CPU 的仿真与回归流程和比赛部分共用同一套工具（Verilator + riscv64 工具链），
实际入口在 `../比赛相关/sim/`：

```bash
# 全回归（其中 10 项是 CPU 定向测试，2 项是外设）
bash ../比赛相关/sim/regress_all.sh
```

单项 CPU 测试的镜像已经预编译在 `/root/*/…hex`（见 `regress_all.sh` 第 4 节），
源码在 `test/` 里。

## 说明

- `sim/` 里保留了历次实验用的一次性脚本（`exp_*.sh`、`dbg*.sh` 等），
  它们是软核调优过程的记录，不影响主流程。
- 核心只有一个版本：`rtl/cpu_core.v`。历史上为对比试过的变体
  （`cpu_s1..s12`、`cpu_d1..d3`、`cpu_lane1only` 等）没有收进来，
  需要时可以从 `docs/软核升级记录.md` 复现。
