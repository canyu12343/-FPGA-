# 主线提交档案

[最近的变更](../../CHANGELOG.md) · [项目首页](../../README.md) · [GitHub 实时提交记录](https://github.com/canyu12343/-FPGA-/commits/main/)

这里逐条记录从初始化到 `7d9b16c` 的 **131 次提交**，包含功能、修正、失败对照、资料和工具。整理仓库及以后的提交见[变更日志](../../CHANGELOG.md)。文件名和版本只代表该次提交，查当前入口请用[文档导航](../README.md)。

| 补充记录 | 改动摘要 | 查看 |
|---|---|---|
| 第 141 次起 | 旧数据可复现性、自动建模、运动与停稳、双目传输、板卡与网页逐帧对账 | [详细变更](../../CHANGELOG.md) · [精度](../V19_PRECISION.md) · [链路](../V19_CHAIN.md) |
| 第 137～140 次 | 收起历史样例、迁移工程路径、统一启动，复验干净检出与原工位开发回放 | [交接记录](../../CHANGELOG.md#2026-12-25--工程目录迁移) · [路径对照](../REPOSITORY_LAYOUT.md) |
| 第 132～136 次 | 整理专题报告、模块导读、提交索引、主页和协作模板 | [五次文档提交](../../CHANGELOG.md#2026-12-25--上一批文档整理) |

| 阶段 | 2026 年日期 | 次数 | 第一条 → 最后一条 |
|---|---|---:|---|
| [副屏直出、移箱测量与回放性能](06-display.md) | 12-23 至 12-25 | 18 | [`9431a6c`](https://github.com/canyu12343/-FPGA-/commit/9431a6cfbd690ecbbfae3dc7a643d2b2d97ba176) → [`7d9b16c`](https://github.com/canyu12343/-FPGA-/commit/7d9b16c00a8dbfee97e90752f4032f9f61e84334) |
| [工作站、片上 XYZ 与光学验证](05-studio.md) | 12-23 | 28 | [`fca42c6`](https://github.com/canyu12343/-FPGA-/commit/fca42c66347b0719a296c9eb2354c56d0c90f2f1) → [`3771e6e`](https://github.com/canyu12343/-FPGA-/commit/3771e6ea26227a02c347ef1a0843db46f13a5bfb) |
| [走廊实拍、独立尺量与机位复核](04-field.md) | 12-22 至 12-23 | 18 | [`f9f9f12`](https://github.com/canyu12343/-FPGA-/commit/f9f9f127965e6bd24cee1723dc58b143ea23dcc2) → [`c99b429`](https://github.com/canyu12343/-FPGA-/commit/c99b42949af08cc8860571d38c3235837cb01695) |
| [固定工位、自动找箱与单帧几何](03-carton.md) | 12-22 | 22 | [`8de0c83`](https://github.com/canyu12343/-FPGA-/commit/8de0c83cd934c9e921e71d13cf8d7f4bbf363634) → [`ff59b76`](https://github.com/canyu12343/-FPGA-/commit/ff59b7661c017248103dd538c319c7ead54d20e8) |
| [VGA 实测、同帧量测与 E97 重建](02-live.md) | 12-22 | 27 | [`f1db7da`](https://github.com/canyu12343/-FPGA-/commit/f1db7dab5433a36b62afbb9f8797378865e1eec8) → [`9ec9e2c`](https://github.com/canyu12343/-FPGA-/commit/9ec9e2c80ea40a7ae8c81f87bdbb803ba79c86f4) |
| [基础工程、串口实测与千兆网接入](01-baseline.md) | 12-17 至 12-21 | 18 | [`75d424e`](https://github.com/canyu12343/-FPGA-/commit/75d424e3420c7e6818a0d9a64a3e6c8e135a4455) → [`a8076cb`](https://github.com/canyu12343/-FPGA-/commit/a8076cb7558b31b47c4c81125538e7985bb267f3) |

## 从工作反查提交

| 队友的问题 | 先查这里 |
|---|---|
| 昨天还能打开实拍，今天首开耗时变了 | [首开计时与本机回放](06-display.md#工作站启动与下一轮目标) |
| 副屏是 60 Hz，为什么三边更新没这么快 | [独立显示与帧率](06-display.md#现场排障和独立显示) · [页面与求解解耦](03-carton.md#从按页面刷新到按曝光计算) |
| 屏幕里只量到两边，是漏检还是拒测 | [遮挡与可见性](03-carton.md#近物遮挡侧棱与加速) · [E98 现场结果](05-studio.md#分离实时和回放入口) |
| 如何查给队友那份采集表单的改动 | [开发组与盲测分离](04-field.md#开发采集与盲测隔离) · [首次交付](01-baseline.md#队友采集和整机接入) |
| 想验收换电脑后的板级工程 | [E97 坏行与重建](02-live.md#同源对照与坏行恢复) · [操作步骤](../V11_SAME_CAMERA_BUILD.md) |

## 如何读一行

1. **短哈希**打开当次提交的完整差异，包括删除和改名。页面中的文件数取 Git 对单次提交的统计，移动文件按当时的差异识别结果计数。
2. **具体改动**概括本次解决的问题。一次提交可能同时涉及脚本、硬件和文档，右侧快照只选其中一份代表文件。
3. **复核重点**给出接手时要检查的条件。写着“应核对”“仍需实测”的句子都是建议或限制，不能当作测试通过。
4. **当时版本**使用提交对应的完整 SHA，保留那时的内容。即使后来报告移到专题目录，这个链接仍可用于复盘。

## 只查看自己落下的改动

在仓库根目录打开 PowerShell。以下命令只查历史和差异，不会切换分支或覆盖本地文件。

~~~powershell
git status -sb
git log --oneline --decorate -10
git show --stat 1ae262d
git diff --stat 53c4da9..7d9b16c
git log --follow --oneline -- docs/reports/board/V11_E97_ACCEPTANCE.md
~~~

例子中，`1ae262d` 可以查到回放启动做了什么。`53c4da9..7d9b16c` 对照稳定彩色取景之后直到本轮门槛记录之间的净变化。如只想看某个目录，在命令末尾加 `-- host_pc/` 或 `-- fpga_core/`。
