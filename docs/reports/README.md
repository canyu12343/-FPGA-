# 历史报告索引

[返回文档导航](../README.md) · [当前验收目标](../V19_PROGRESS.md) · [整理前的目录快照](https://github.com/canyu12343/-FPGA-/tree/7d9b16c00a8dbfee97e90752f4032f9f61e84334/docs)

这里收录 **98 份**独立报告。找旧书签时，在本页按 `Ctrl+F` 搜原文件名。表格右列保留了原名，每份报告原先都在 `docs/` 顶层。历史报告中的版本、成绩和“下一步”只对应写作当时的状态。

[三维定位与箱体几何](#三维定位与箱体几何) · [轮廓与光学测量](#轮廓与光学测量) · [自动建模与跟踪](#自动建模与跟踪) · [实拍与误差分析](#实拍与误差分析) · [工作站与演示](#工作站与演示) · [板端集成与直连显示](#板端集成与直连显示) · [千兆网与主机接收](#千兆网与主机接收) · [早期方案与交接](#早期方案与交接)

## 三维定位与箱体几何

从 Q6 前景、可见面到六面约束。优先读实物反例，区分表面中心、箱体中心和推算的隐藏边。 [查看目录](geometry/)

| 研究问题 | 报告文件 |
|---|---|
| 重新选面后的实物误差 | [`V13_OPTICAL_AUDIT.md`](geometry/V13_OPTICAL_AUDIT.md) |
| 轮廓吻合度与真实尺寸误差 | [`V13_INVERSE_RENDERING.md`](geometry/V13_INVERSE_RENDERING.md) |
| 从两眼轮廓到装箱试算 | [`V12_SIX_PLANES.md`](geometry/V12_SIX_PLANES.md) |
| 体积的发布条件与几何复核 | [`V12_STEREO_GUARD.md`](geometry/V12_STEREO_GUARD.md) |
| 实物三边误差从哪里来 | [`V12_OPTICAL_TESTS.md`](geometry/V12_OPTICAL_TESTS.md) |
| 双立面朝向与接地点联合搜索 | [`V12_ANGULAR.md`](geometry/V12_ANGULAR.md) |
| 几何解算器与立体匹配器的独立检验 | [`V11_MATCHING_RIG.md`](geometry/V11_MATCHING_RIG.md) |
| 固定工位与四距离对照 | [`V11_FIXED_BENCH.md`](geometry/V11_FIXED_BENCH.md) |
| 固定工位的平面印刷反例 | [`V11_DESK_RELIEF.md`](geometry/V11_DESK_RELIEF.md) |
| 亮度连成一片时的 Q6 候选和近物否决 | [`V11_Q6_LOCATION.md`](geometry/V11_Q6_LOCATION.md) |
| 减少点云飞点，同时保留箱体轮廓 | [`V11_AXIAL_STUDY.md`](geometry/V11_AXIAL_STUDY.md) |
| V10 纸箱测量复盘 | [`V10_BOX_RECONSTRUCTION.md`](geometry/V10_BOX_RECONSTRUCTION.md) |
| V10 算法内核与几何 | [`V10_CORE_AND_GEOMETRY.md`](geometry/V10_CORE_AND_GEOMETRY.md) |
| PG200 双目定位、点云与箱体计量 | [`V9_LOCATOR_METROLOGY.md`](geometry/V9_LOCATOR_METROLOGY.md) |
| PG200 三维定位、箱体测量与建模复核 | [`V9_METROLOGY_REVIEW.md`](geometry/V9_METROLOGY_REVIEW.md) |
| 仅以实测视差为来源的箱体可见面 | [`V9_FOREGROUND.md`](geometry/V9_FOREGROUND.md) |
| 片上箱体定位的算术和前景验证 | [`V9_FPGA_POSITION.md`](geometry/V9_FPGA_POSITION.md) |
| 双目标定、采样精度和三维尺度 | [`V9_RECTIFICATION.md`](geometry/V9_RECTIFICATION.md) |
| 八帧融合到底改善了什么 | [`V9_TEMPORAL_GEOMETRY.md`](geometry/V9_TEMPORAL_GEOMETRY.md) |
| 冻结帧上的可见面定位复核 | [`V9_VISIBLE_CENTROID.md`](geometry/V9_VISIBLE_CENTROID.md) |
| 可见面和三维定位的反例验证 | [`V13_VISIBLE_EDGES.md`](geometry/V13_VISIBLE_EDGES.md) |

## 轮廓与光学测量

适合排查薄边膨胀、单面厚度不可见、箱上印刷线被误当棱线等问题。 [查看目录](optics/)

| 研究问题 | 报告文件 |
|---|---|
| 从两眼分别找三条竖边，再量三维尺寸 | [`V13_SILHOUETTE.md`](optics/V13_SILHOUETTE.md) |
| 同一条边线，是真箱角还是印刷图案 | [`V12_CHALLENGE.md`](optics/V12_CHALLENGE.md) |
| 同帧双目棱线和无空桌起测对比 | [`V11_STEREO_EDGES.md`](optics/V11_STEREO_EDGES.md) |
| 一对图像能量出多少，哪些证据来自 FPGA | [`V11_SINGLE_PAIR_OPTICS.md`](optics/V11_SINGLE_PAIR_OPTICS.md) |
| 后沿、印刷线和接触边的双目复核 | [`V11_ROOF_PROJECTION.md`](optics/V11_ROOF_PROJECTION.md) |
| 纸盒转角、遮挡与两面复核 | [`V11_RETURN_FACE.md`](optics/V11_RETURN_FACE.md) |
| 双目轮廓精测与静态 8 帧 | [`V11_PRECISION_SHOT.md`](optics/V11_PRECISION_SHOT.md) |
| 双目侧棱复核与单面计量 K2 | [`V11_INDEPENDENT_SIDES.md`](optics/V11_INDEPENDENT_SIDES.md) |
| 真机正面跨度的独立检查 | [`V11_FRONT_CHECK.md`](optics/V11_FRONT_CHECK.md) |
| 双目独立轮廓冷启动实验 | [`V11_COLD_CONTOURS.md`](optics/V11_COLD_CONTOURS.md) |
| 纸盒顶面与静置复核 | [`V11_CARTON_STATIC.md`](optics/V11_CARTON_STATIC.md) |
| 纸盒同帧建模 · 多条折边的几何复核 | [`V11_CARTON_FOLDS.md`](optics/V11_CARTON_FOLDS.md) |
| 可见上边、表面定位与厚度约束 | [`V11_ANGLE_STUDY.md`](optics/V11_ANGLE_STUDY.md) |
| 正对单面时的相邻面复核 | [`V11_ADJACENT_FACES.md`](optics/V11_ADJACENT_FACES.md) |

## 自动建模与跟踪

关注首次输出、换箱、遮挡和失效撤销。跟踪到物体与重新量得三边分开看。 [查看目录](motion/)

| 研究问题 | 报告文件 |
|---|---|
| 取走、换箱与弱纹理下的自动工位测量 | [`V11_VERIFIED_DESK.md`](motion/V11_VERIFIED_DESK.md) |
| 固定桌面的连续测量与起测损失 | [`V11_SEQUENCE_START.md`](motion/V11_SEQUENCE_START.md) |
| 用同一曝光重新找箱体 | [`V11_SAME_EXPOSURE.md`](motion/V11_SAME_EXPOSURE.md) |
| 已定位箱体的连续三边测量 | [`V11_REMEASURE.md`](motion/V11_REMEASURE.md) |
| 冷启动、重新测量与跟踪的对比 | [`V11_MOTION.md`](motion/V11_MOTION.md) |
| 三边重测的可观测性与失败对照 | [`V11_IN_FRAME_COMPARISON.md`](motion/V11_IN_FRAME_COMPARISON.md) |
| 首次自动重建的延时与拒测 | [`V11_FAST_START.md`](motion/V11_FAST_START.md) |
| 纸盒模式实测与独立计数 | [`V11_CARTON_WINDOW.md`](motion/V11_CARTON_WINDOW.md) |
| 实时纸盒识别与不同帧率的计算 | [`V11_CARTON_THROUGHPUT.md`](motion/V11_CARTON_THROUGHPUT.md) |
| 纸盒按到帧求解 | [`V11_CARTON_STREAM.md`](motion/V11_CARTON_STREAM.md) |
| 多帧测量与运动中重新估计三边 | [`V11_BURST_AND_PROFILES.md`](motion/V11_BURST_AND_PROFILES.md) |
| 双目工作站第三轮实测与复核 | [`V11_AUTOMATIC_SOLIDS.md`](motion/V11_AUTOMATIC_SOLIDS.md) |
| 固定机位连续换箱与计量验证 | [`V11_AUTOMATIC_DESK.md`](motion/V11_AUTOMATIC_DESK.md) |

## 实拍与误差分析

按实物摆位、相机姿态、空场和尺量依据阅读。对比表包含拒测，避免只看成功帧。 [查看目录](measurement/)

| 研究问题 | 报告文件 |
|---|---|
| 三次换角度测量能否修正箱体尺寸 | [`V13_MULTIVIEW.md`](measurement/V13_MULTIVIEW.md) |
| 换角度复测，以及两种物理约束的收益和代价 | [`V12_REPEATED_MEASUREMENT.md`](measurement/V12_REPEATED_MEASUREMENT.md) |
| 给测量台增加空场参照和可核对的表面点 | [`V13_GROUND.md`](measurement/V13_GROUND.md) |
| 一张棋盘核验两只镜头和片上视差 | [`V13_FIELD_GAUGE.md`](measurement/V13_FIELD_GAUGE.md) |
| 从双目画面查到同一帧的 FPGA 实测点 | [`V13_SURFACE_POINTS.md`](measurement/V13_SURFACE_POINTS.md) |
| 找箱与三维坐标的同帧验收 | [`V11_POSITION_REVIEW.md`](measurement/V11_POSITION_REVIEW.md) |
| 走廊实拍的双目几何原型 | [`V11_FIELD_GEOMETRY.md`](measurement/V11_FIELD_GEOMETRY.md) |
| 走廊多视面几何实测 | [`V11_CORRIDOR_COMPARISON.md`](measurement/V11_CORRIDOR_COMPARISON.md) |
| 赛题对照与算法选型 | [`V11_CONTEST_ACCURACY.md`](measurement/V11_CONTEST_ACCURACY.md) |

## 工作站与演示

了解工作站在不同版本如何呈现读数、定位依据和拒测原因。现场请从当前工作站入口开始。 [查看目录](studio/)

| 研究问题 | 报告文件 |
|---|---|
| 走廊实拍三维回放与现场展示 | [`V16_FIELD_VIEW.md`](studio/V16_FIELD_VIEW.md) |
| 四点测量与自动结果分开验收 | [`V13_OPERATOR.md`](studio/V13_OPERATOR.md) |
| 12 月 23 日早间验收记录 | [`V12_MORNING.md`](studio/V12_MORNING.md) |
| 12 月 23 日阶段验收与演示步骤 | [`PG200_STAGE_20261223.md`](studio/PG200_STAGE_20261223.md) |
| 四档走廊巡览和双目在线自检 | [`V11_TOUR_AND_CHECKS.md`](studio/V11_TOUR_AND_CHECKS.md) |
| VGA 可见面快速定位与整机时延 | [`V11_SURFACE_PERFORMANCE.md`](studio/V11_SURFACE_PERFORMANCE.md) |
| 现场实测与独立量尺 | [`V11_RULER.md`](studio/V11_RULER.md) |
| 同帧空间量距与可见面复核 | [`V11_POINT_MEASUREMENT.md`](studio/V11_POINT_MEASUREMENT.md) |
| 同一帧里的两个三维位置 | [`V11_LOCATION_PROOF.md`](studio/V11_LOCATION_PROOF.md) |
| 深度、点云与近障证据 | [`V11_DEPTH_EVIDENCE.md`](studio/V11_DEPTH_EVIDENCE.md) |
| 网页直接找箱与断帧显示 | [`V11_CARTON_LIVE.md`](studio/V11_CARTON_LIVE.md) |
| 现场定位与建模验证 | [`V11_BOARD_AND_MEASUREMENT.md`](studio/V11_BOARD_AND_MEASUREMENT.md) |

## 板端集成与直连显示

区分板内仿真、内部时序和副屏实物结果。查看摄像头曝光、坏行恢复或 HDMI 状态时先确认固件。 [查看目录](board/)

| 研究问题 | 报告文件 |
|---|---|
| 双目直连副屏的稳定恢复版本 | [`V15_STANDALONE_HDMI.md`](board/V15_STANDALONE_HDMI.md) |
| 双目 42 FPS 试验与适用范围 | [`V15_CAMERA_RATE.md`](board/V15_CAMERA_RATE.md) |
| HDMI 直接输出验收 | [`V14_DIRECT_VIDEO.md`](board/V14_DIRECT_VIDEO.md) |
| 盘古 200 双目遥测与 HDMI 直连排查 | [`V13_HDMI_FIELD.md`](board/V13_HDMI_FIELD.md) |
| E99 从 FPGA 坐标到双目工作站 | [`V12_HW_XYZ.md`](board/V12_HW_XYZ.md) |
| 本地显示与从传感器引脚到模型的验证 | [`V11_LOCAL_VIDEO.md`](board/V11_LOCAL_VIDEO.md) |
| 亮部保护与同步曝光对照 | [`V11_HIGHLIGHT_REVIEW.md`](board/V11_HIGHLIGHT_REVIEW.md) |
| E97 副屏排障 | [`V11_HDMI_CHECK.md`](board/V11_HDMI_CHECK.md) |
| 传感器坏行后的帧恢复 | [`V11_FRAME_RECOVERY.md`](board/V11_FRAME_RECOVERY.md) |
| E98 整机组装与双轴支持位 | [`V11_E98_INTEGRATION.md`](board/V11_E98_INTEGRATION.md) |
| PG200 E98 上板验收 | [`V11_E98_ACCEPTANCE.md`](board/V11_E98_ACCEPTANCE.md) |
| E97 实机验收与三份实现 | [`V11_E97_ACCEPTANCE.md`](board/V11_E97_ACCEPTANCE.md) |
| 双目控制总线与实流完整性 | [`V11_BUS_AND_LINK.md`](board/V11_BUS_AND_LINK.md) |
| V10 真板传输与显示 | [`V10_WIRED_BRINGUP.md`](board/V10_WIRED_BRINGUP.md) |

## 千兆网与主机接收

检查从发送时序、接收完整性到页面显示的差异。不能把不同试验窗口的帧率直接相加或拼成一次结果。 [查看目录](transport/)

| 研究问题 | 报告文件 |
|---|---|
| 125 MHz 网口发送时序 · 三组同种子对照 | [`V13_TX_TIMING.md`](transport/V13_TX_TIMING.md) |
| E99 实机完整帧接收对照 | [`V13_RECEIVER.md`](transport/V13_RECEIVER.md) |
| 三种主机收包方式与双窗口实测 | [`V11_RECEIVER_COMPARISON.md`](transport/V11_RECEIVER_COMPARISON.md) |
| 真实接收、失效处理与接口审核 | [`V11_INPUT_RECOVERY.md`](transport/V11_INPUT_RECOVERY.md) |

## 早期方案与交接

这些文件保留当时的计划、假设和复现条件。旧任务说明仅用作项目沿革记录。 [查看目录](design/)

| 研究问题 | 报告文件 |
|---|---|
| V9 整机联调移交 | [`OMNISTEREO_V9_HANDOFF.md`](design/OMNISTEREO_V9_HANDOFF.md) |
| V7 与 V7.1 技术交接 | [`OMNISTEREO_V7_HANDOFF.md`](design/OMNISTEREO_V7_HANDOFF.md) |
| V6.1 阶段进度与遗留问题 | [`V61_PROGRESS.md`](design/V61_PROGRESS.md) |
| V5 架构与实测报告 | [`PDS_V5_PERFORMANCE_REPORT.md`](design/PDS_V5_PERFORMANCE_REPORT.md) |
| V4 时序、资源和计量改造 | [`PDS_V4_OPTIMIZATION_REPORT.md`](design/PDS_V4_OPTIMIZATION_REPORT.md) |
| V3 综合评审与验收 | [`PDS_V3_CHAMPIONSHIP_REPORT.md`](design/PDS_V3_CHAMPIONSHIP_REPORT.md) |
| V2 布局布线与性能记录 | [`PDS_V2_SILICON_REPORT.md`](design/PDS_V2_SILICON_REPORT.md) |
| V4 工程实施蓝图 | [`OMNISTEREO_V4_BLUEPRINT.md`](design/OMNISTEREO_V4_BLUEPRINT.md) |
| V3 到 V4 微架构评审交接 | [`GPT_ASTRA_OPTIMIZATION_BRIEF_V4.md`](design/GPT_ASTRA_OPTIMIZATION_BRIEF_V4.md) |
| PG2L200H 早期资源和展示方案 | [`FPGA_OPTIMIZATION_GUIDE.md`](design/FPGA_OPTIMIZATION_GUIDE.md) |
| 最初的架构审查与交接背景 | [`TECHNICAL_HANDOVER_FOR_CLAUDE.md`](design/TECHNICAL_HANDOVER_FOR_CLAUDE.md) |

## 相关附件

[旧版展示预览图](design/figures/)只用于回顾界面演变。两份旧桥接文本保存在 [design](design/) 目录，均为历史记录。当前的工程启动、协作和采集说明见[仓库首页](../../README.md)。
