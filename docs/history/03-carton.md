# 固定工位、自动找箱与单帧几何

[变更总览](../../CHANGELOG.md) · [文档导航](../README.md) · [较早阶段](02-live.md) · [较新阶段](04-field.md) · [查看整段差异](https://github.com/canyu12343/-FPGA-/compare/9ec9e2c80ea40a7ae8c81f87bdbb803ba79c86f4...ff59b7661c017248103dd538c319c7ead54d20e8)

2026-12-22 · 22 次提交 · 北京时间 · 新提交在前

这段提交集中解决两个常见故障。一是网页一直在刷新，实际没有产生新的三边结果。二是桌面、电线或印刷线被当成箱体棱边。

**接手时先看**　查错时保留一对同时曝光的左右图、对应 Q6 和置信度的身份信息。运动中的位置、静置时的尺寸和帧率分别验收。不要在公开 Issue 上传实拍。

[建模与跟踪](../reports/README.md#自动建模与跟踪) · [光学边界](../reports/README.md#轮廓与光学测量)

点击短哈希看该次改动，右栏打开当时的文件快照。文件数来自 Git 对该提交的统计。复核建议用于交接，历史结论以对应版本的记录为准。

## 近物遮挡、侧棱与加速

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`ff59b76`](https://github.com/canyu12343/-FPGA-/commit/ff59b7661c017248103dd538c319c7ead54d20e8)<br>12-22 18:36 | **评估单帧光学加速** · 16 个文件<br>联合分析当次两眼边缘，使用 252 对开发输入对比原生加速和几何解算。 | 184 次有箱、68 次对照，双目场景由解析模型生成，视差来自 RTL。 | [文档](https://github.com/canyu12343/-FPGA-/blob/ff59b7661c017248103dd538c319c7ead54d20e8/docs/V11_SINGLE_PAIR_OPTICS.md) |
| [`faa9868`](https://github.com/canyu12343/-FPGA-/commit/faa98684c64ca486e9b00f0435d54fdf6d0c6682)<br>12-22 18:10 | **保留可量出的侧棱** · 16 个文件<br>检查两眼竖边并允许报告部分已测边长，缺少证据的方向不补造。 | 完整三边的通过数与只测到一个面的次数分开记录。 | [文档](https://github.com/canyu12343/-FPGA-/blob/faa98684c64ca486e9b00f0435d54fdf6d0c6682/docs/V11_INDEPENDENT_SIDES.md) |
| [`ebb72ec`](https://github.com/canyu12343/-FPGA-/commit/ebb72ecec79a451821044dfc9e8a32704209c5b9)<br>12-22 17:43 | **核对相邻面与遮挡** · 21 个文件<br>对转角、相邻墙面和挡在前面的近物进行当前帧核验。 | 局部遮挡时标明缺失区域，避免将近物边当成箱体侧边。 | [文档](https://github.com/canyu12343/-FPGA-/blob/ebb72ecec79a451821044dfc9e8a32704209c5b9/docs/V11_RETURN_FACE.md) |
| [`6b99562`](https://github.com/canyu12343/-FPGA-/commit/6b9956246f9e16f6018b63db042495867fc62505)<br>12-22 16:42 | **试验 Q6 候选定位** · 15 个文件<br>在亮度边界不清时使用硬件视差提议目标，加入前景冲突和负样本检查。 | 这项是开发对照，不能据此宣称已切换在线默认算法。 | [文档](https://github.com/canyu12343/-FPGA-/blob/6b9956246f9e16f6018b63db042495867fc62505/docs/V11_Q6_LOCATION.md) |

## 从按页面刷新到按曝光计算

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`f55be06`](https://github.com/canyu12343/-FPGA-/commit/f55be0640945c2085c58f27b1acf319d52d4dd2f)<br>12-22 16:02 | **启用工位独立复测** · 20 个文件<br>固定空桌模式增加空间 Q6、对象变化和可追溯的复测结果。 | 只影响相应工位模式，普通识别和像素点读需分别验收。 | [文档](https://github.com/canyu12343/-FPGA-/blob/f55be0640945c2085c58f27b1acf319d52d4dd2f/docs/V11_VERIFIED_DESK.md) |
| [`8710f71`](https://github.com/canyu12343/-FPGA-/commit/8710f71c730bb35aabb8f7010e495455ab75ea7d)<br>12-22 15:55 | **拆分跨度误差来源** · 3 个文件<br>比较由 Q6 平面和独立边缘得到的正面跨度，对照设备投影。 | 正面宽高偏差先定位到边缘或几何尺度，再决定改哪一层。 | [文档](https://github.com/canyu12343/-FPGA-/blob/8710f71c730bb35aabb8f7010e495455ab75ea7d/docs/V11_FRONT_CHECK.md) |
| [`2e17ac3`](https://github.com/canyu12343/-FPGA-/commit/2e17ac3dc87344394a952c2e2042a22ba6800950)<br>12-22 15:45 | **区分跟踪与换箱** · 4 个文件<br>利用当前帧再次获取桌面尺寸，检查旧跟踪是否被不同物体接替。 | 回归时依次移动、拿走、换箱，确认旧姿态不会直接套到新物体。 | [源码](https://github.com/canyu12343/-FPGA-/blob/2e17ac3dc87344394a952c2e2042a22ba6800950/docs/v11_verify/warm_predict.py) |
| [`b96187c`](https://github.com/canyu12343/-FPGA-/commit/b96187c336dc3f7ab7d0b4bcea55dca6191951a2)<br>12-22 15:33 | **比较运动中重新起测** · 7 个文件<br>比较独立拟合与稀疏光度精修，用两套 RTL 开发序列观察起测损失。 | 连续帧相关，不能把帧数等同独立摆位数。该比较未替换实时服务。 | [文档](https://github.com/canyu12343/-FPGA-/blob/b96187c336dc3f7ab7d0b4bcea55dca6191951a2/docs/V11_SEQUENCE_START.md) |
| [`2a42005`](https://github.com/canyu12343/-FPGA-/commit/2a42005cc0b0329368bdb0a7ef0e7852009f77fa)<br>12-22 15:27 | **排除箱盖上的伪后沿** · 13 个文件<br>两眼共用几何后沿，用附近视差变化检查顶面印刷横条。 | 后沿证据不足时不要把标签当箱体真实宽度。 | [文档](https://github.com/canyu12343/-FPGA-/blob/2a42005cc0b0329368bdb0a7ef0e7852009f77fa/docs/V11_ROOF_PROJECTION.md) |
| [`2a97cc3`](https://github.com/canyu12343/-FPGA-/commit/2a97cc3283a5d028c418b1fb03bb04ced6467899)<br>12-22 15:00 | **按到帧驱动求解** · 7 个文件<br>收到有效曝光后安排纸盒拟合，让计算与网页绘制节拍分离。 | 缩小窗口或降低刷新率时，核对硬件接收和独立计算是否仍按预期进行。 | [文档](https://github.com/canyu12343/-FPGA-/blob/2a97cc3283a5d028c418b1fb03bb04ced6467899/docs/V11_CARTON_STREAM.md) |

## 避免错认桌边与印刷线

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`86d80af`](https://github.com/canyu12343/-FPGA-/commit/86d80afa5adb17011cb5f55797c4ce97b1d925d3)<br>12-22 14:51 | **联合检查双眼边与墙面** · 19 个文件<br>在同一曝光里核对边线和 Q6 立面，对比不同首次搜索方式。 | 改动位于 PC 侧。开发对照不能替代远距离实物精度。 | [文档](https://github.com/canyu12343/-FPGA-/blob/86d80afa5adb17011cb5f55797c4ce97b1d925d3/docs/V11_STEREO_EDGES.md) |
| [`6d6443e`](https://github.com/canyu12343/-FPGA-/commit/6d6443e45123e7399580f302b666417e3d245e97)<br>12-22 14:19 | **补充平面印刷反例** · 12 个文件<br>对桌上印刷图案检查相对高度和侧面证据，限制平面被误建为薄箱。 | 空桌加印刷纸也是有效反例，不能只测空白背景。 | [文档](https://github.com/canyu12343/-FPGA-/blob/6d6443e45123e7399580f302b666417e3d245e97/docs/V11_DESK_RELIEF.md) |
| [`d252133`](https://github.com/canyu12343/-FPGA-/commit/d25213337a9a7a8f9ddd55c917b13caad39a3403)<br>12-22 14:12 | **绑定试验与实际曝光** · 14 个文件<br>关联每次拟合结果和现场帧，静止流程复用已核验的中间结果。 | 重复读取同一曝光不算第二次独立量测，比较时按帧号去重。 | [文档](https://github.com/canyu12343/-FPGA-/blob/d25213337a9a7a8f9ddd55c917b13caad39a3403/docs/V11_CARTON_WINDOW.md) |
| [`eb046b7`](https://github.com/canyu12343/-FPGA-/commit/eb046b7b1469f152bb7661d86ecb1dcc7e8a9b36)<br>12-22 13:48 | **处理带印刷的顶面** · 15 个文件<br>用原生视差复核箱盖，增加受运动约束的静置八帧求解。 | 物体或手移动时重新取得连续曝光，不能强行拼成一组。 | [文档](https://github.com/canyu12343/-FPGA-/blob/eb046b7b1469f152bb7661d86ecb1dcc7e8a9b36/docs/V11_CARTON_STATIC.md) |
| [`ee87412`](https://github.com/canyu12343/-FPGA-/commit/ee8741253bd81559a4e74a9c5ff205fefb397921)<br>12-22 13:27 | **复核纸盒折边** · 8 个文件<br>左右眼分别检查候选折线，再用硬件 Q6 确认深度依据。 | 标签和封箱印刷可能形成强边，需核对另一眼对应位置。 | [文档](https://github.com/canyu12343/-FPGA-/blob/ee8741253bd81559a4e74a9c5ff205fefb397921/docs/V11_CARTON_FOLDS.md) |
| [`5b333f4`](https://github.com/canyu12343/-FPGA-/commit/5b333f4e4820da1f9fc2188f3ffad683c35766dd)<br>12-22 13:11 | **分开统计模型速度** · 19 个文件<br>加快同帧拟合，仪表单独计数真正独立量出的模型。 | 比较整帧、页面刷新和三边结果三个读数，避免用显示频率代替求解速度。 | [文档](https://github.com/canyu12343/-FPGA-/blob/5b333f4e4820da1f9fc2188f3ffad683c35766dd/docs/V11_CARTON_THROUGHPUT.md) |
| [`3ed4b8b`](https://github.com/canyu12343/-FPGA-/commit/3ed4b8b7ccfedff9f7f01ad542bd0c3e51eb73d8)<br>12-22 12:39 | **排除桌边与电线** · 26 个文件<br>加强纸盒候选筛选，断流时保持页面稳定，另查 E98 传感器输入路径。 | 对照有箱、无箱与干扰物，区分真机图像和 E98 输入验证。 | [文档](https://github.com/canyu12343/-FPGA-/blob/3ed4b8b7ccfedff9f7f01ad542bd0c3e51eb73d8/docs/V11_E98_INTEGRATION.md) |

## 固定工位和双目取景

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`70e5c26`](https://github.com/canyu12343/-FPGA-/commit/70e5c264222f6b448742d8047d0a1ae01ba42d34)<br>12-22 12:21 | **核对三份 E97 布线** · 3 个文件<br>汇总三组内部时序、两份实现的实机观察、接收间断及布线后功耗估计。 | 三个种子内部通过，现场持续整帧和尺寸精度仍需另验。 | [文档](https://github.com/canyu12343/-FPGA-/blob/70e5c264222f6b448742d8047d0a1ae01ba42d34/docs/V11_E97_ACCEPTANCE.md) |
| [`cef36e4`](https://github.com/canyu12343/-FPGA-/commit/cef36e40a074339656613debd6d9d4cfaa13cbe6)<br>12-22 12:15 | **稳定双目取景** · 19 个文件<br>短时断流时保留取景，增加双目与纸盒窗口，并比较直接求解和空桌方案。 | 画面停留时看时间戳与输入状态，静态保留不代表在连续接收。 | [文档](https://github.com/canyu12343/-FPGA-/blob/cef36e40a074339656613debd6d9d4cfaa13cbe6/docs/V11_FIELD_PARCEL.md) |
| [`21a3f2f`](https://github.com/canyu12343/-FPGA-/commit/21a3f2f07ec5ad20ebbd5ee2bebded2827807486)<br>12-22 11:12 | **检验双轴支持位** · 11 个文件<br>比较光学和空间置信度，在 1,522 次 VGA 开发曝光上检查可逆标志。 | 解析硬件标志前先确认配置，不能把附加标志当作视差数值。 | [文档](https://github.com/canyu12343/-FPGA-/blob/21a3f2f07ec5ad20ebbd5ee2bebded2827807486/docs/V11_AXIAL_STUDY.md) |
| [`e2724f8`](https://github.com/canyu12343/-FPGA-/commit/e2724f8d8aa295af90db989d482a9449504b8dc5)<br>12-22 10:58 | **增加两点量距** · 14 个文件<br>在冻结帧上读取两个点和已核验表面，加入工位和仪器对照。 | 人工点选与自动三边分别统计，不能把手动量距算成自动识别。 | [文档](https://github.com/canyu12343/-FPGA-/blob/e2724f8d8aa295af90db989d482a9449504b8dc5/docs/V11_POINT_MEASUREMENT.md) |
| [`8de0c83`](https://github.com/canyu12343/-FPGA-/commit/8de0c83cd934c9e921e71d13cf8d7f4bbf363634)<br>12-22 10:22 | **连续换箱与空桌参照** · 36 个文件<br>用同机位空桌检查当前纸箱，验证多视面几何和移走后的结果撤销。 | 开始前核对相机固定、支撑面未变，换箱后检查新模型的帧号。 | [文档](https://github.com/canyu12343/-FPGA-/blob/8de0c83cd934c9e921e71d13cf8d7f4bbf363634/docs/V11_AUTOMATIC_DESK.md) |
