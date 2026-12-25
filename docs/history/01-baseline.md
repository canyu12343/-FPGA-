# 基础工程、串口实测与千兆网接入

[变更总览](../../CHANGELOG.md) · [文档导航](../README.md) · [较新阶段](02-live.md)

2026-12-17 至 2026-12-21 · 18 次提交 · 北京时间 · 新提交在前

这一段建立了最初的工程边界。先有独立的离线实验和串口测量，随后加入千兆网采集与整机协议。复现旧记录前，核对是串口缩略图、OSV8 原图还是 OSC9 深度。

**接手时先看**　现在换电脑采图请从[队友手册](../../verification/teammate_field_kit/README.md)开始。历史压缩包不能单独代表当前工作树。

[实测工具](../../verification/board_test_kit/README.md) · [早期设计与交接](../reports/README.md#早期方案与交接)

点击短哈希看该次改动，右栏打开当时的文件快照。文件数来自 Git 对该提交的统计。复核建议用于交接，历史结论以对应版本的记录为准。

## 队友采集和整机接入

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`a8076cb`](https://github.com/canyu12343/-FPGA-/commit/a8076cb7558b31b47c4c81125538e7985bb267f3)<br>12-21 07:45 | **保留阶段证据** · 193 个文件<br>收录选定的时序、软件回归和开发场景结果。 | 这是证据归档，后续比较仍需匹配当时的输入和工程配置。 | [快照](https://github.com/canyu12343/-FPGA-/tree/a8076cb7558b31b47c4c81125538e7985bb267f3) |
| [`d910ad3`](https://github.com/canyu12343/-FPGA-/commit/d910ad380258c719e9b20a508ffcd189e4d6b182)<br>12-21 07:44 | **接入千兆网整机** · 578 个文件<br>整合双目处理、OSC9 工作站和独立 OSV8 采集工具，完善板级对照。 | 原图采集和完整深度使用不同固件、端口及接收方式，先选用途再连板。 | [文档](https://github.com/canyu12343/-FPGA-/blob/d910ad380258c719e9b20a508ffcd189e4d6b182/docs/OMNISTEREO_V9_HANDOFF.md) |
| [`9953906`](https://github.com/canyu12343/-FPGA-/commit/99539060fc4e344636b585f20a8da313ae7ff9a4)<br>12-20 00:32 | **发布队友采集说明** · 2 个文件<br>首次提供现场手册和当时的采集套件快照。 | 现在优先按主线同机换电脑手册执行，避免仅使用历史压缩包。 | [文档](https://github.com/canyu12343/-FPGA-/blob/99539060fc4e344636b585f20a8da313ae7ff9a4/teammate_field_kit/TEAMMATE_FIELD_MANUAL.md) |

## 相机与尺量采集

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`95d9454`](https://github.com/canyu12343/-FPGA-/commit/95d94546fe1d2b281595fa74b67130ebc7d4fe5d)<br>12-18 23:10 | **修复串口清理并记录标定** · 3 个文件<br>调整 COM9 接收清理方式，留存 18 mm 棋盘的历史标定结果。 | 复用前必须核对分辨率和相机状态，不要直接用于另一种裁剪模式。 | [用例](https://github.com/canyu12343/-FPGA-/blob/95d94546fe1d2b281595fa74b67130ebc7d4fe5d/board_test_kit/03_calibration/capture_calib_pairs.py) |
| [`cd17b4e`](https://github.com/canyu12343/-FPGA-/commit/cd17b4e4c679578e21441fac0590c4c0f4f4f353)<br>12-18 23:03 | **筛掉标定异常** · 2 个文件<br>检查左右角点翻转和异常样本，强化箱体参数输入检查。 | 约 0.087 像素是当次标定的残差，不能当作尺寸误差。 | [用例](https://github.com/canyu12343/-FPGA-/blob/cd17b4e4c679578e21441fac0590c4c0f4f4f353/board_test_kit/03_calibration/capture_calib_pairs.py) |
| [`3923487`](https://github.com/canyu12343/-FPGA-/commit/3923487597ca30e06d94439e720f881783fcd554)<br>12-18 22:46 | **增加棋盘与角点备选** · 3 个文件<br>加入 A4 棋盘、接收缓存清理和角点检测备用路径。 | 拍摄前要量打印后的实际格距，并核对角点排列。 | [用例](https://github.com/canyu12343/-FPGA-/blob/3923487597ca30e06d94439e720f881783fcd554/board_test_kit/03_calibration/capture_calib_pairs.py) |
| [`bf61ab2`](https://github.com/canyu12343/-FPGA-/commit/bf61ab28b5139f4e1bfb2c230604040e848318b9)<br>12-18 22:35 | **修复下载流程退出** · 7 个文件<br>给下载脚本增加 Tcl 退出路径，并记录双摄 V6 的 PG2L200H 真机核对。 | 遇到终端一直不退出，先检查这个脚本版本及实际下载状态。 | [用例](https://github.com/canyu12343/-FPGA-/blob/bf61ab28b5139f4e1bfb2c230604040e848318b9/board_test_kit/01_build_and_program/prog_live_uart_v5.tcl) |
| [`0b30639`](https://github.com/canyu12343/-FPGA-/commit/0b306396e2bc5e64a01a7faddc9a35757b58d830)<br>12-18 22:13 | **调整近距操作说明** · 2 个文件<br>补充空间有限时的标定与实物拍摄步骤。 | 桌面短距离数据单独标注，不要并入走廊正式距离评分。 | [文档](https://github.com/canyu12343/-FPGA-/blob/0b306396e2bc5e64a01a7faddc9a35757b58d830/board_test_kit/README_%E4%B8%8A%E6%9D%BF%E5%AE%9E%E6%B5%8B%E6%8C%87%E5%8D%97.md) |
| [`aea1b23`](https://github.com/canyu12343/-FPGA-/commit/aea1b2377a9482eb3cae10de5fee35475424f3f1)<br>12-18 21:48 | **接入 COM9 诊断** · 6 个文件<br>增加 B0 准备检查、B5 双摄重放脚本及串口在线解析。 | 确认数据包来自匹配的固件，重放一致性不能替代动态帧率测试。 | [用例](https://github.com/canyu12343/-FPGA-/blob/aea1b2377a9482eb3cae10de5fee35475424f3f1/board_test_kit/06_dual_uart_v6_diag/prog_dual_uart_v6.tcl) |

## 从导入工程到离线对照

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`460d349`](https://github.com/canyu12343/-FPGA-/commit/460d349d9df8951280681a9de2a708585b2ed760)<br>12-17 23:05 | **归入阶段审查** · 14 个文件<br>汇总 A3、A6、A8 记录及第三阶段工程审查。 | 对照不同算法时同时保留退化场景与超时项。 | [文档](https://github.com/canyu12343/-FPGA-/blob/460d349d9df8951280681a9de2a708585b2ed760/docs/V61_PROGRESS.md) |
| [`7359c22`](https://github.com/canyu12343/-FPGA-/commit/7359c22b45c3fb36240031af7567022a67416588)<br>12-17 21:56 | **恢复吞吐与消融工具** · 76 个文件<br>修正 Verilator 根目录、路径引号、Windows 链接依赖和 sgm_conf 键，归入部分阶段日志。 | 应按完整帧的接纳周期判断吞吐，编译成功只证明工具可运行。 | [用例](https://github.com/canyu12343/-FPGA-/blob/7359c22b45c3fb36240031af7567022a67416588/board_test_kit/05_offline_heavy_runs/ablation_suite_v61.py) |
| [`51b44e4`](https://github.com/canyu12343/-FPGA-/commit/51b44e4787eefeb19f08a9c12d712678e267ebd7)<br>12-17 21:08 | **修复阶段选择** · 1 个文件<br>正确拆分 PowerShell 命令行传入的逗号分隔阶段列表。 | 回看旧批次时确认实际执行的阶段，避免把缺失结果当成测试通过。 | [用例](https://github.com/canyu12343/-FPGA-/blob/51b44e4787eefeb19f08a9c12d712678e267ebd7/board_test_kit/RUN_ALL_A_MARATHON.ps1) |
| [`4e53719`](https://github.com/canyu12343/-FPGA-/commit/4e53719fa40063c2c28ff1c848c754f40d90c7d9)<br>12-17 11:56 | **修正批处理提前失败** · 20 个文件<br>修正 UART 工程时序报告流程、生产链看门狗及批量参数传递。 | 遇到早期脚本中止，先核对故障发生在调用层还是 RTL 检查。 | [用例](https://github.com/canyu12343/-FPGA-/blob/4e53719fa40063c2c28ff1c848c754f40d90c7d9/board_test_kit/01_build_and_program/build_live_uart_v5.tcl) |
| [`bf04a7b`](https://github.com/canyu12343/-FPGA-/commit/bf04a7b0c4615160461a2f1d1482095c61369223)<br>12-17 11:21 | **扩展到 A1～A8** · 13 个文件<br>加入第二组未见测试、消融、位流构建和压力检查，撤掉原 A5 清理入口。 | 此后 A5 指第二组未见集。调试时按阶段选择，不要把盲测当成常规回归。 | [文档](https://github.com/canyu12343/-FPGA-/blob/bf04a7b0c4615160461a2f1d1482095c61369223/board_test_kit/README_%E4%B8%8A%E6%9D%BF%E5%AE%9E%E6%B5%8B%E6%8C%87%E5%8D%97.md) |
| [`44bde41`](https://github.com/canyu12343/-FPGA-/commit/44bde410b022d2248011d64fa2a957a59cc360ad)<br>12-17 11:10 | **集中实验入口** · 14 个文件<br>增加 PowerShell 菜单、离线与实板分组脚本，联动修改 II=2、Verilator 和计量代码。 | 旧结果需同时记录选择的阶段和 RTL 版本，避免只比脚本名称。 | [文档](https://github.com/canyu12343/-FPGA-/blob/44bde410b022d2248011d64fa2a957a59cc360ad/board_test_kit/README_%E4%B8%8A%E6%9D%BF%E5%AE%9E%E6%B5%8B%E6%8C%87%E5%8D%97.md) |
| [`2aa1943`](https://github.com/canyu12343/-FPGA-/commit/2aa1943fffab878d4d156c283eebd3bd3062858a)<br>12-17 10:53 | **拆分板测工具** · 30 个文件<br>清理根目录并建立独立的 board_test_kit，记录 V6.1 进度和内核 PDS 结果。 | 109.29 MHz 对应当时内核配置，不能换算成整机实收帧率。 | [文档](https://github.com/canyu12343/-FPGA-/blob/2aa1943fffab878d4d156c283eebd3bd3062858a/docs/V61_PROGRESS.md) |
| [`90eb011`](https://github.com/canyu12343/-FPGA-/commit/90eb011dc2382e642eb616c9ab7531599e4ce458)<br>12-17 09:58 | **导入 V6 工程** · 1071 个文件<br>将立体内核、系统顶层、计量、板卡工具与早期验证资料放进同一仓库。 | 查最初接口时从这个版本开始，核对当时的相机与位宽配置。 | [文档](https://github.com/canyu12343/-FPGA-/blob/90eb011dc2382e642eb616c9ab7531599e4ce458/docs/V6_SPRINT_EVIDENCE.md) |
| [`75d424e`](https://github.com/canyu12343/-FPGA-/commit/75d424e3420c7e6818a0d9a64a3e6c8e135a4455)<br>12-17 09:55 | **建立仓库** · 1 个文件<br>创建最初的 README。 | 这里只能追溯立项，尚无可构建工程。 | [文档](https://github.com/canyu12343/-FPGA-/blob/75d424e3420c7e6818a0d9a64a3e6c8e135a4455/README.md) |
