# 走廊实拍、独立尺量与机位复核

[变更总览](../../CHANGELOG.md) · [文档导航](../README.md) · [较早阶段](03-carton.md) · [较新阶段](05-studio.md) · [查看整段差异](https://github.com/canyu12343/-FPGA-/compare/ff59b7661c017248103dd538c319c7ead54d20e8...c99b42949af08cc8860571d38c3235837cb01695)

2026-12-22 至 2026-12-23 · 18 次提交 · 北京时间 · 新提交在前

从本机 OSC9 实拍到独立评分。脚本记录是否收齐、是否静止、参照是否还能使用。组数齐全与测量达标是两个结论。

**接手时先看**　此处是对原有采集工作的追溯，不要求队友重新拍摄。换电脑采集与原电脑 OSC9 补拍分开阅读。

[走廊拍摄](../V11_HALLWAY_CAPTURE.md) · [原机补拍](../V11_ISSUE1_CAPTURE.md) · [实物误差](../reports/README.md#实拍与误差分析)

点击短哈希看该次改动，右栏打开当时的文件快照。文件数来自 Git 对该提交的统计。复核建议用于交接，历史结论以对应版本的记录为准。

## 跨机位验证与副屏排障

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`c99b429`](https://github.com/canyu12343/-FPGA-/commit/c99b42949af08cc8860571d38c3235837cb01695)<br>12-23 00:36 | **比较两批走廊实物** · 13 个文件<br>在两次拍摄中核对多视面长方体，另外报告只测到可见面的情况。 | 区分完整模型、部分表面和拒测，并按实际摆位统计。 | [文档](https://github.com/canyu12343/-FPGA-/blob/c99b42949af08cc8860571d38c3235837cb01695/docs/V11_CORRIDOR_COMPARISON.md) |
| [`4c28806`](https://github.com/canyu12343/-FPGA-/commit/4c28806a73fe0e29330556133744a47eec4219f9)<br>12-22 23:45 | **加入独立 HDMI 探针** · 13 个文件<br>增加 720p60 和 1080p60 图案以及有线诊断，隔离相机、深度与显示路径。 | 彩条稳定只说明该时序下的图案输出可用，不计作双目实拍通过。 | [文档](https://github.com/canyu12343/-FPGA-/blob/4c28806a73fe0e29330556133744a47eec4219f9/docs/V11_HDMI_CHECK.md) |
| [`6fd5c56`](https://github.com/canyu12343/-FPGA-/commit/6fd5c56bee8ade144856d67d832b92a4786e67b8)<br>12-22 23:17 | **记录跨机位失败** · 7 个文件<br>先封存开发组预测再评分，明确报告部分方法换机位后未能保持效果。 | 不得用同一摆位成绩推断其他机位，失败组仍需保留。 | [文档](https://github.com/canyu12343/-FPGA-/blob/6fd5c56bee8ade144856d67d832b92a4786e67b8/docs/V11_FIELD_GEOMETRY.md) |
| [`ae0c300`](https://github.com/canyu12343/-FPGA-/commit/ae0c300756dfe9f6b8ee2f5536cb6a07534f6b4e)<br>12-22 23:13 | **区分副屏与板内状态** · 3 个文件<br>独立记录 HDMI 接收端检测和 PG200 内部预览指示。 | 板内状态正常不足以说明实体屏幕已经显示，仍需目视确认。 | [文档](https://github.com/canyu12343/-FPGA-/blob/ae0c300756dfe9f6b8ee2f5536cb6a07534f6b4e/docs/V11_HDMI_CHECK.md) |
| [`aa53376`](https://github.com/canyu12343/-FPGA-/commit/aa53376c3cb23d03d43ac7de22adbdffa196a2a7)<br>12-22 22:54 | **用立面约束顶面** · 3 个文件<br>利用双目墙面支持估计可见顶面，检查箱盖上的假后沿。 | 看不到可靠后沿时保留不确定性，正面可量不等于厚度可量。 | [用例](https://github.com/canyu12343/-FPGA-/blob/aa53376c3cb23d03d43ac7de22adbdffa196a2a7/docs/v11_verify/test_field_lid.py) |
| [`13b9ebd`](https://github.com/canyu12343/-FPGA-/commit/13b9ebda60d84c7a73c613470511c82cb7985467)<br>12-22 22:44 | **恢复相邻竖直面** · 6 个文件<br>由原生双目短序列估计两个竖直墙面，加入独立配准核对。 | 检验两个面的支撑点和交线，避免把背景平面拼成第二个面。 | [用例](https://github.com/canyu12343/-FPGA-/blob/13b9ebda60d84c7a73c613470511c82cb7985467/docs/v11_verify/test_field_backdrop.py) |

## 开发采集与盲测隔离

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`50dc043`](https://github.com/canyu12343/-FPGA-/commit/50dc043389fd192468d8c2ca5034928ff97835b6)<br>12-22 22:08 | **避免旧角度标签残留** · 2 个文件<br>启动新会话或切换采集组时清空未核验的俯角备注。 | 现场无法确定俯角时可留空，不能把旧值当成新机位实测。 | [源码](https://github.com/canyu12343/-FPGA-/blob/50dc043389fd192468d8c2ca5034928ff97835b6/docs/v11_verify/field_form.py) |
| [`e68247f`](https://github.com/canyu12343/-FPGA-/commit/e68247f99a9e3351c60de253b10be5bc7c91c050)<br>12-22 22:07 | **分开记录俯角和背景位移** · 2 个文件<br>按开发组分别报告原生深度估计的地面角度和双目背景偏移。 | 估计俯角变化不一定代表支架移动，要同时看两眼配准。 | [源码](https://github.com/canyu12343/-FPGA-/blob/e68247f99a9e3351c60de253b10be5bc7c91c050/docs/v11_verify/field_registration.py) |
| [`cb2384d`](https://github.com/canyu12343/-FPGA-/commit/cb2384d1255f331ae13c62c8c82839803a31aa03)<br>12-22 22:04 | **约束地面支持点** · 2 个文件<br>只有射线与地面相交且处于可测范围时，才允许对地面投票。 | 远墙和超出测量范围的地面不能作为有效覆盖。 | [用例](https://github.com/canyu12343/-FPGA-/blob/cb2384d1255f331ae13c62c8c82839803a31aa03/docs/v11_verify/test_field_support.py) |
| [`6399330`](https://github.com/canyu12343/-FPGA-/commit/6399330c085f758b5f41b5d5a1fcaacedfa4e5ec)<br>12-22 21:42 | **分离预测和尺量评分** · 9 个文件<br>在开发拍摄组比较视差边缘与双目直线几何，评分独立于求解。 | 先生成估计，再读取对应尺量信息，防止真实尺寸进入预测。 | [文档](https://github.com/canyu12343/-FPGA-/blob/6399330c085f758b5f41b5d5a1fcaacedfa4e5ec/docs/V11_ISSUE1_CAPTURE.md) |
| [`aff6387`](https://github.com/canyu12343/-FPGA-/commit/aff6387f561da4ef1ca5617e3c1e87ae4dde54d5)<br>12-22 21:40 | **检查空场能否复用** · 9 个文件<br>左右眼分别检查对齐并核验原生深度支持，保留不适用原因。 | 即使支架看似没有移动，也要检查背景配准再复用参照。 | [文档](https://github.com/canyu12343/-FPGA-/blob/aff6387f561da4ef1ca5617e3c1e87ae4dde54d5/docs/V11_ISSUE1_CAPTURE.md) |
| [`ad8b61b`](https://github.com/canyu12343/-FPGA-/commit/ad8b61b7d813e759506bd35c40ac46d9f5a101b4)<br>12-22 21:21 | **改善现场表单** · 7 个文件<br>增加地面取景指引，区分操作者输入，核对补充的空场参照。 | 切换分组后复查当前输入，不能沿用上一组的角度或距离。 | [文档](https://github.com/canyu12343/-FPGA-/blob/ad8b61b7d813e759506bd35c40ac46d9f5a101b4/docs/V11_ISSUE1_CAPTURE.md) |
| [`a6a26c0`](https://github.com/canyu12343/-FPGA-/commit/a6a26c0f607f72b8eff440688dae3a243b8a8b7d)<br>12-22 20:53 | **增加尺量与分组隔离** · 10 个文件<br>支持原机补录镜头高度、地面距离等尺量信息，独立保存由操作者保管的评估组。 | 开发数据可做诊断。盲测只核对回执，不在讨论区贴标签或照片。 | [文档](https://github.com/canyu12343/-FPGA-/blob/a6a26c0f607f72b8eff440688dae3a243b8a8b7d/docs/V11_ISSUE1_CAPTURE.md) |

## 触发、静止和空场

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`bc692ac`](https://github.com/canyu12343/-FPGA-/commit/bc692acb295846a82da8f50bf1f1ff75b397f461)<br>12-22 20:11 | **扩大地面取样范围** · 4 个文件<br>使用分散的硬件支持点估计地面，比较不同区域给出的稳定性。 | 只在一角有深度时要检查覆盖情况，不能把局部平面直接外推到整幅图。 | [文档](https://github.com/canyu12343/-FPGA-/blob/bc692acb295846a82da8f50bf1f1ff75b397f461/docs/V11_HALLWAY_CAPTURE.md) |
| [`d3b5c07`](https://github.com/canyu12343/-FPGA-/commit/d3b5c0755b26eaf6cbcdf252e1d314e45601598d)<br>12-22 20:08 | **拍摄前查局部运动** · 4 个文件<br>保存前检查局部静止条件，将已知运动组排除在静态开发回放外。 | 保留拒绝及原因。记录完整和场景静止是两项独立检查。 | [文档](https://github.com/canyu12343/-FPGA-/blob/d3b5c0755b26eaf6cbcdf252e1d314e45601598d/docs/V11_HALLWAY_CAPTURE.md) |
| [`7cf6278`](https://github.com/canyu12343/-FPGA-/commit/7cf62783223e0ee9f18728f1e792e826a21b8b59)<br>12-22 19:56 | **保留同曝光的 Q6** · 5 个文件<br>允许随原图保留硬件视差和可信度，增加整组 OSC9 离线完整性核对。 | 分析前核对帧号、眼序和数据类型，缺失原生视差不能冒充硬件测量。 | [文档](https://github.com/canyu12343/-FPGA-/blob/7cf62783223e0ee9f18728f1e792e826a21b8b59/docs/V11_HALLWAY_CAPTURE.md) |
| [`7c2c259`](https://github.com/canyu12343/-FPGA-/commit/7c2c259f820ffc4ab7df82cd4d9d52b60f968626)<br>12-22 19:46 | **用平放棋盘量机位** · 3 个文件<br>根据地面棋盘估计镜头高度与俯角，可只取角点而不保存照片。 | 棋盘需要贴地放平，竖立棋盘只能回答另一类标定问题。 | [文档](https://github.com/canyu12343/-FPGA-/blob/7c2c259f820ffc4ab7df82cd4d9d52b60f968626/docs/V11_HALLWAY_CAPTURE.md) |
| [`f9f9f12`](https://github.com/canyu12343/-FPGA-/commit/f9f9f127965e6bd24cee1723dc58b143ea23dcc2)<br>12-22 19:40 | **建立本机 OSC9 采集** · 18 个文件<br>核对静态精测，并加入本机触发、现场成组保存与独立完整性检查。 | 这是原电脑的 OSC9 路径，另一台电脑要先核对固件和接收方式。 | [文档](https://github.com/canyu12343/-FPGA-/blob/f9f9f127965e6bd24cee1723dc58b143ea23dcc2/docs/V11_PRECISION_SHOT.md) |
