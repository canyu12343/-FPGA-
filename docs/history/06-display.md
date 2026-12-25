# 副屏直出、移箱测量与回放性能

[变更总览](../../CHANGELOG.md) · [文档导航](../README.md) · [较早阶段](05-studio.md) · [查看整段差异](https://github.com/canyu12343/-FPGA-/compare/3771e6ea26227a02c347ef1a0843db46f13a5bfb...7d9b16c00a8dbfee97e90752f4032f9f61e84334)

2026-12-23 至 2026-12-25 · 18 次提交 · 北京时间 · 新提交在前

这段提交解释了为什么实屏能显示 42 帧彩色双目，却仍然需要单独核对完整深度输出，以及为什么视觉上连续的模型不表示每帧都重新求得了三边。

**接手时先看**　最容易误用的是把 60 Hz 扫描、约 42 FPS 双目取景、电脑有效深度接收和三边计算次数混为同一个指标。几项都要单独报。

[直连显示](../V16_DIRECT_PANEL.md) · [完整深度候选](../V17_DIRECT_DISPLAY.md) · [实测汇总](../V18_STATION_REVIEW.md) · [验收目标](../V19_PROGRESS.md)

点击短哈希看该次改动，右栏打开当时的文件快照。文件数来自 Git 对该提交的统计。复核建议用于交接，历史结论以对应版本的记录为准。

## 工作站启动与下一轮目标

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`7d9b16c`](https://github.com/canyu12343/-FPGA-/commit/7d9b16c00a8dbfee97e90752f4032f9f61e84334)<br>12-25 18:20 | **明确本轮起点** · 28 个文件<br>归入行差、地面和局部运动检查工具，记录离线目标及本机归档边界。 | 现场链路、实物精度和识别速度仍需验证。诊断工具的加入没有改变生产标定或在线默认算法。 | [文档](https://github.com/canyu12343/-FPGA-/blob/7d9b16c00a8dbfee97e90752f4032f9f61e84334/docs/V19_PROGRESS.md) |
| [`1ae262d`](https://github.com/canyu12343/-FPGA-/commit/1ae262df7efbd3ce9f660266fbadc7fb57f38c3e)<br>12-25 16:06 | **加速回放首开** · 12 个文件<br>并行准备并复核开发清单，调整以量测结果为主的演示视图。 | 同进程清单一次对照由 14.252 秒降至 2.692 秒。两个新进程取得第一组完整数据约 5.65 秒，两种计时不可混用。 | [文档](https://github.com/canyu12343/-FPGA-/blob/1ae262df7efbd3ce9f660266fbadc7fb57f38c3e/docs/V18_STATION_REVIEW.md) |

## 深度热图与建模边界

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`aa1d479`](https://github.com/canyu12343/-FPGA-/commit/aa1d4796b5eb3f60dee9fae16126e601487c2e4e)<br>12-23 21:42 | **展示约束不足与反例** · 6 个文件<br>标出模型哪些方向缺少观测，记录走廊和运动对照。 | 短边重拟合未提高三边通过率，保留原六面基准。不要把合成移动当成实拍。 | [文档](https://github.com/canyu12343/-FPGA-/blob/aa1d4796b5eb3f60dee9fae16126e601487c2e4e/docs/V17_MODEL_AND_MOVEMENT.md) |
| [`3c3ce71`](https://github.com/canyu12343/-FPGA-/commit/3c3ce71167f02500dbf2d751cff3c4750f2f6a39)<br>12-23 21:42 | **拆开跟踪和独立计量** · 20 个文件<br>区分移动中的目标位置和静置尺寸，比较空场变化轮廓与原生 Q6。 | 影子、反光也会改变背景，不能直接拿变化区域当真实箱底。 | [源码](https://github.com/canyu12343/-FPGA-/blob/3c3ce71167f02500dbf2d751cff3c4750f2f6a39/docs/v11_verify/check_edge_spread.py) |
| [`aa6aa29`](https://github.com/canyu12343/-FPGA-/commit/aa6aa29d74198dfa7dd1f48d1e52ea9dccedb7b9)<br>12-23 21:17 | **加入相对高度视图** · 10 个文件<br>按测得的箱底计算带符号高度，核验显示配置之间的区别。 | 参考面有误差时高度颜色也会偏，须同时检查原生视差和量尺。 | [文档](https://github.com/canyu12343/-FPGA-/blob/aa6aa29d74198dfa7dd1f48d1e52ea9dccedb7b9/docs/V17_WORKSTATION_AND_MOTION.md) |
| [`0dd144b`](https://github.com/canyu12343/-FPGA-/commit/0dd144b4e4bba0749358a4916c21a0451371c0a6)<br>12-23 21:17 | **核查 V17 逐点着色** · 13 个文件<br>保留同一个小块内各像素的有效性，复核 E99 显示候选的布线与数字扫描。 | 仍使用降采样的代表视差。单种子内部通过不代表外部接口及实屏都已通过。 | [文档](https://github.com/canyu12343/-FPGA-/blob/0dd144b4e4bba0749358a4916c21a0451371c0a6/docs/V17_DIRECT_DISPLAY.md) |
| [`71d96dd`](https://github.com/canyu12343/-FPGA-/commit/71d96dd2049236b6c177a667dfe2cf2cf170cc25)<br>12-23 20:46 | **区分热图可信程度** · 12 个文件<br>将原生有效 Q6 与弱可信码分开呈现，提供移箱恢复检查流程。 | 显示时不把补色当新增深度，实际运动性能还需现场验收。 | [文档](https://github.com/canyu12343/-FPGA-/blob/71d96dd2049236b6c177a667dfe2cf2cf170cc25/docs/V17_WORKSTATION_AND_MOTION.md) |

## 彩色取景与离线巡览

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`7124c85`](https://github.com/canyu12343/-FPGA-/commit/7124c859d8baa18f26ed41701e501635480eede1)<br>12-23 20:21 | **分离稳定依据与末帧覆盖** · 7 个文件<br>将多帧重复出现的几何支持与最后一帧实际显示范围分开统计。 | 解释模型时说明哪部分被测到、哪部分根据长方体约束推断。 | [文档](https://github.com/canyu12343/-FPGA-/blob/7124c859d8baa18f26ed41701e501635480eede1/docs/V16_FIELD_VIEW.md) |
| [`83aee32`](https://github.com/canyu12343/-FPGA-/commit/83aee32b0fc156ecf3a9675edac357195a06ba31)<br>12-23 20:07 | **分开面板验证和走廊回放** · 16 个文件<br>检查 E99 面板实现，增加本机三维走廊查看页。 | 同机开发记录可离线查看，换电脑只拉源码不会取得实拍素材。 | [文档](https://github.com/canyu12343/-FPGA-/blob/83aee32b0fc156ecf3a9675edac357195a06ba31/docs/V16_FIELD_VIEW.md) |
| [`53c4da9`](https://github.com/canyu12343/-FPGA-/commit/53c4da9ed378ca2e8f5d24830cd9316469a4f0b9)<br>12-23 19:24 | **确认彩色取景实屏** · 12 个文件<br>记录约 42 FPS 的彩色双摄直连结果，另检查可选 PLL 和面板实现。 | 这是可对照的稳定取景版本，无法据此宣称完整深度同步达到 42 FPS。 | [文档](https://github.com/canyu12343/-FPGA-/blob/53c4da9ed378ca2e8f5d24830cd9316469a4f0b9/docs/V16_DIRECT_PANEL.md) |
| [`38f3571`](https://github.com/canyu12343/-FPGA-/commit/38f3571441bb2d13c7b00e4e0f31727e47e92e17)<br>12-23 18:57 | **增加彩色双目面板** · 12 个文件<br>接入 RGB565 和每眼独立帧率读数，加入完整扫描回归。 | 先确认两眼各自更新，再看 HUD 文字、色彩与移动响应。 | [文档](https://github.com/canyu12343/-FPGA-/blob/38f3571441bb2d13c7b00e4e0f31727e47e92e17/docs/V16_DIRECT_PANEL.md) |
| [`d043949`](https://github.com/canyu12343/-FPGA-/commit/d043949b77671c65e2e75d3912efcc077d73540f)<br>12-23 18:15 | **在 FPGA 绘制中文面板** · 14 个文件<br>增加中文提示和状态栏，使用 76 次数字扫描检查换页。 | 扫描回归验证布局与页面切换，不能代替操作者观察实体屏幕。 | [源码](https://github.com/canyu12343/-FPGA-/blob/d043949b77671c65e2e75d3912efcc077d73540f/docs/v11_verify/guard_panel.py) |

## 现场排障和独立显示

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`24eecab`](https://github.com/canyu12343/-FPGA-/commit/24eecab2ff427f994a560e2381d85040c5bbf9f1)<br>12-23 17:55 | **比较 30 与 42 Hz 输出** · 23 个文件<br>单独检查两档直连显示，记录实际视频缓存换页与 HDMI 扫描。 | 屏幕刷新可以重复同一图像，性能报告应按实际换入的新图计数。 | [文档](https://github.com/canyu12343/-FPGA-/blob/24eecab2ff427f994a560e2381d85040c5bbf9f1/docs/v11_verify/hdmi_guard_notes.md) |
| [`38a2767`](https://github.com/canyu12343/-FPGA-/commit/38a2767465b50ff45b837bf6b71947361de40456)<br>12-23 17:45 | **恢复独立双目灰度** · 16 个文件<br>通过独立时钟和视频输出检查恢复灰度取景，实屏观察到两眼稳定跟随。 | 该对照版关闭完整深度和网络，适合定位显示路径问题。 | [文档](https://github.com/canyu12343/-FPGA-/blob/38a2767465b50ff45b837bf6b71947361de40456/docs/V15_STANDALONE_HDMI.md) |
| [`b88ee0a`](https://github.com/canyu12343/-FPGA-/commit/b88ee0a6e66725bb91ed559c5668d6de00eee4ec)<br>12-23 17:22 | **增加 42 Hz 相机配置** · 28 个文件<br>准备更快的双摄时序并让主机量测按采集节拍判断有效期。 | 此处是候选配置，核对传感器、整帧和计算速度要分层进行。 | [文档](https://github.com/canyu12343/-FPGA-/blob/b88ee0a6e66725bb91ed559c5668d6de00eee4ec/docs/V15_CAMERA_RATE.md) |
| [`59ab3d9`](https://github.com/canyu12343/-FPGA-/commit/59ab3d9a0768008ef1dcb7926b79242d3f45416b)<br>12-23 16:58 | **记录实屏瞬断** · 12 个文件<br>核查寄存后的 HDMI 输出并保留短暂显示后失稳的实物现象。 | 不要只用彩条或内部时钟证明整机稳定，需在同一固件下持续看实屏。 | [文档](https://github.com/canyu12343/-FPGA-/blob/59ab3d9a0768008ef1dcb7926b79242d3f45416b/docs/V14_DIRECT_VIDEO.md) |
| [`51c5bba`](https://github.com/canyu12343/-FPGA-/commit/51c5bba1728421e81de7aeb2a0f096a8bac5781d)<br>12-23 16:03 | **分开显示和接收证据** · 8 个文件<br>拆分 HDMI 输出与主机遥测，要求静态流程等待八次新曝光。 | 网络有数据不意味着副屏已亮，旧帧重复不能算完成新一组。 | [文档](https://github.com/canyu12343/-FPGA-/blob/51c5bba1728421e81de7aeb2a0f096a8bac5781d/docs/V13_HDMI_FIELD.md) |
| [`9431a6c`](https://github.com/canyu12343/-FPGA-/commit/9431a6cfbd690ecbbfae3dc7a643d2b2d97ba176)<br>12-23 15:26 | **收拢阶段验收资料** · 4 个文件<br>整理阶段复核方法、现场顺序、工作站入口与展示说明。 | 现场数据、历史记录和离线复现实验要各自说明来源。 | [文档](https://github.com/canyu12343/-FPGA-/blob/9431a6cfbd690ecbbfae3dc7a643d2b2d97ba176/docs/PG200_STAGE_20261223.md) |
