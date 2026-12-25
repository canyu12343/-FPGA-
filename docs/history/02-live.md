# VGA 实测、同帧量测与 E97 重建

[变更总览](../../CHANGELOG.md) · [文档导航](../README.md) · [较早阶段](01-baseline.md) · [较新阶段](03-carton.md) · [查看整段差异](https://github.com/canyu12343/-FPGA-/compare/a8076cb7558b31b47c4c81125538e7985bb267f3...9ec9e2c80ea40a7ae8c81f87bdbb803ba79c86f4)

2026-12-22 · 27 次提交 · 北京时间 · 新提交在前

从可见面量距推进到多面重建。此阶段逐渐把识别依据、量尺评分、页面刷新和真机接收分开记录。E92 到 E97 的配置不能混用。

**接手时先看**　排查无画面先确认板端配置和 UDP 端口。排查有画面无尺寸，再看可见面、时效、两眼和空场条件。

[整机运行](../V11_LIVE_CHAIN.md) · [同机重建](../V11_SAME_CAMERA_BUILD.md) · [接收实验](../reports/README.md#千兆网与主机接收)

点击短哈希看该次改动，右栏打开当时的文件快照。文件数来自 Git 对该提交的统计。复核建议用于交接，历史结论以对应版本的记录为准。

## 同源对照与坏行恢复

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`9ec9e2c`](https://github.com/canyu12343/-FPGA-/commit/9ec9e2c80ea40a7ae8c81f87bdbb803ba79c86f4)<br>12-22 09:40 | **建立 E97 源码重建** · 44 个文件<br>取消受损行对应的帧，加入可从 Git 复原的板端与主机配置。 | 换电脑时依据同机清单重建并重新绑定网卡，保留原眼序与标定。 | [文档](https://github.com/canyu12343/-FPGA-/blob/9ec9e2c80ea40a7ae8c81f87bdbb803ba79c86f4/docs/V11_SAME_CAMERA_BUILD.md) |
| [`5ce813e`](https://github.com/canyu12343/-FPGA-/commit/5ce813e6d7031e5a276d02df768bf9d9bcaf664f)<br>12-22 09:06 | **补齐置信度辅助模块** · 1 个文件<br>纳入 support_views.py，补齐硬件掩码选择和输入依据。 | 单独摘取上一提交复现时，要同时带上这项依赖。 | [源码](https://github.com/canyu12343/-FPGA-/blob/5ce813e6d7031e5a276d02df768bf9d9bcaf664f/host_pc/geometry_v11/support_views.py) |
| [`5be6dd8`](https://github.com/canyu12343/-FPGA-/commit/5be6dd817f57349b5b58e969a5ee597f5edceb46)<br>12-22 09:05 | **覆盖双摄输入末行故障** · 44 个文件<br>从相机引脚激励到同帧复测和 HDMI 叠加，记录末行损坏反例。 | 回归必须包含坏行、拒绝残帧及后续恢复，不能仅验证正常曝光。 | [文档](https://github.com/canyu12343/-FPGA-/blob/5be6dd817f57349b5b58e969a5ee597f5edceb46/docs/V11_LOCAL_VIDEO.md) |
| [`0f00775`](https://github.com/canyu12343/-FPGA-/commit/0f0077597424699574d922ccd38127f9cd276b1b)<br>12-22 08:44 | **复核三份 E95 工程** · 2 个文件<br>比较三次布线，并记录独立接收与工作站负载下的网络间断。 | 内部时序收敛后仍需实测电脑能连续收到多少帧。 | [文档](https://github.com/canyu12343/-FPGA-/blob/0f0077597424699574d922ccd38127f9cd276b1b/docs/V11_BUS_AND_LINK.md) |
| [`9fa38b8`](https://github.com/canyu12343/-FPGA-/commit/9fa38b830364fe7136c85cedae82f7ce3959e9ee)<br>12-22 08:14 | **复核深度依据与五区告警** · 11 个文件<br>区分直接测得和经关联得到的深度，用 1,522 次 RTL 曝光核对告警。 | 这是仿真样本数，告警正确性和箱体尺寸另行验收。 | [文档](https://github.com/canyu12343/-FPGA-/blob/9fa38b830364fe7136c85cedae82f7ce3959e9ee/docs/V11_DEPTH_EVIDENCE.md) |
| [`fe83dc2`](https://github.com/canyu12343/-FPGA-/commit/fe83dc26cf6e154696b87ed39469a7909d2f4e6f)<br>12-22 07:57 | **比较首次找箱与两面重建** · 19 个文件<br>在固定 RTL 曝光上比较独立轮廓、运动后重拟合和两面几何。 | 独立轮廓在复杂桌面存在误报，不能仅凭出数率把它设为自动补救。 | [文档](https://github.com/canyu12343/-FPGA-/blob/fe83dc26cf6e154696b87ed39469a7909d2f4e6f/docs/V11_COLD_CONTOURS.md) |

## 多帧、量尺和输入恢复

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`d237706`](https://github.com/canyu12343/-FPGA-/commit/d237706a2c6949fe7f9868839e77d6665b482324)<br>12-22 07:36 | **隔离接收与处理** · 37 个文件<br>拆开接收、积压恢复和同帧定位检查，避免页面负载阻塞取流。 | 对比只收包和打开工作站两种状态，确认恢复后不会继续显示积压帧。 | [文档](https://github.com/canyu12343/-FPGA-/blob/d237706a2c6949fe7f9868839e77d6665b482324/docs/V11_INPUT_RECOVERY.md) |
| [`4a30256`](https://github.com/canyu12343/-FPGA-/commit/4a302561d5ae1fca1a1f1b7d6a51610e0e7b2b55)<br>12-22 06:54 | **记录 E95 真机与估算** · 2 个文件<br>补充 SRAM 上板、内部时序、功耗估计和现场深度证据。 | 报告中把软件估算功耗和仪器实测功耗分列。 | [文档](https://github.com/canyu12343/-FPGA-/blob/4a302561d5ae1fca1a1f1b7d6a51610e0e7b2b55/docs/V11_BUS_AND_LINK.md) |
| [`bdf3a4e`](https://github.com/canyu12343/-FPGA-/commit/bdf3a4ec7f70f0ee235afc3fb759da6f99b0f586)<br>12-22 06:23 | **试验无空场八帧测量** · 9 个文件<br>用连续曝光的共同证据重建纸箱，增加运动否决条件。 | 静止和移动的测试都要做，不能把跨姿态的八帧直接平均。 | [文档](https://github.com/canyu12343/-FPGA-/blob/bdf3a4ec7f70f0ee235afc3fb759da6f99b0f586/docs/V11_BURST_AND_PROFILES.md) |
| [`c1cfc5c`](https://github.com/canyu12343/-FPGA-/commit/c1cfc5cbaae0ef8756d1173204884acc1a641146)<br>12-22 06:16 | **按当前双目重新量三边** · 23 个文件<br>固定工位逐次重新估计三个方向，并把已交付帧计入统计。 | 移动前后分别核对真实输出，避免重复显示旧结果推高测量次数。 | [文档](https://github.com/canyu12343/-FPGA-/blob/c1cfc5cbaae0ef8756d1173204884acc1a641146/docs/V11_REMEASURE.md) |
| [`35ce589`](https://github.com/canyu12343/-FPGA-/commit/35ce589137793e04f809226364f03961602477c4)<br>12-22 05:58 | **引入定时实测记录** · 12 个文件<br>按固定时间窗口保存计数，把尺量评分和浏览器显示覆盖率独立统计。 | 验收时保留起止时间、帧数与失败原因，标尺尺寸只给评分端。 | [文档](https://github.com/canyu12343/-FPGA-/blob/35ce589137793e04f809226364f03961602477c4/docs/V11_BUS_AND_LINK.md) |
| [`b422755`](https://github.com/canyu12343/-FPGA-/commit/b4227550c9f3d408a7f011eab4a57a72f86abda9)<br>12-22 05:47 | **修正 SCCB 与静止检查** · 23 个文件<br>调整总线换向时序，强化静止判定，追查工作站有线收包缺口。 | 把寄存器通信异常、目标运动和网口丢帧分别记录。 | [文档](https://github.com/canyu12343/-FPGA-/blob/b4227550c9f3d408a7f011eab4a57a72f86abda9/docs/V11_BUS_AND_LINK.md) |
| [`c16e824`](https://github.com/canyu12343/-FPGA-/commit/c16e824e6a50b07049eb3f03e772f81f3a64d0f5)<br>12-22 05:33 | **比较八帧和自由拟合** · 13 个文件<br>在同一批硬件曝光上比较多帧方案与光学重拟合。 | 比较误差时检查各自拒测了多少，防止只保留容易量的样本。 | [文档](https://github.com/canyu12343/-FPGA-/blob/c16e824e6a50b07049eb3f03e772f81f3a64d0f5/docs/V11_BURST_AND_PROFILES.md) |

## 遮挡、曝光和结果失效

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`3c21fd8`](https://github.com/canyu12343/-FPGA-/commit/3c21fd8272ffd992dddbcf2bc83035ce0531c4ba)<br>12-22 04:57 | **增加已知模型跟踪** · 18 个文件<br>用已核验尺寸作为跟踪参照，检测当前曝光是否还能支持目标。 | 保留原尺寸来源和当前帧号，跟踪成功不计为一次独立重测。 | [文档](https://github.com/canyu12343/-FPGA-/blob/3c21fd8272ffd992dddbcf2bc83035ce0531c4ba/docs/V11_MOTION.md) |
| [`a7407c4`](https://github.com/canyu12343/-FPGA-/commit/a7407c43d69028a526794fc10f5086ca37da7662)<br>12-22 04:49 | **上板核对 E94** · 6 个文件<br>记录曝光环路的真机表现，说明单面条件下厚度的不可观测性。 | 亮度恢复后仍无厚度时，检查摆位和另一面证据，不应直接放松门槛。 | [文档](https://github.com/canyu12343/-FPGA-/blob/a7407c43d69028a526794fc10f5086ca37da7662/docs/V11_HIGHLIGHT_REVIEW.md) |
| [`be9c4e1`](https://github.com/canyu12343/-FPGA-/commit/be9c4e1d19200f1f7f1d24d121c41e54039846ad)<br>12-22 04:42 | **撤销失去深度的旧结果** · 4 个文件<br>即使左右灰度不变，局部深度消失也让旧量测过期。 | 检验时要遮挡目标或撤掉深度依据，确认读数确实被撤销。 | [文档](https://github.com/canyu12343/-FPGA-/blob/be9c4e1d19200f1f7f1d24d121c41e54039846ad/docs/V11_LIVE_CHAIN.md) |
| [`b83c29c`](https://github.com/canyu12343/-FPGA-/commit/b83c29c0f1808373f435503b1e95b40264ecc97d)<br>12-22 04:32 | **复核 HDMI 停顿恢复** · 3 个文件<br>在两个时钟域下核对 RGB 输出、停顿和恢复，对照布线源码。 | 仿真能说明数字逻辑行为，仍需要实体屏幕确认稳定显示。 | [文档](https://github.com/canyu12343/-FPGA-/blob/b83c29c0f1808373f435503b1e95b40264ecc97d/docs/V11_BOARD_AND_MEASUREMENT.md) |
| [`60221c0`](https://github.com/canyu12343/-FPGA-/commit/60221c0d5f2afad23174dae58528f96bdda2fae9)<br>12-22 04:23 | **增加摆位提示与恢复入口** · 10 个文件<br>按标定信息给出摆放提示，提供本机已核验 SRAM 会话恢复流程。 | 恢复仅用于匹配的本机环境，会切换板上运行内容，不能当成普通网页启动。 | [文档](https://github.com/canyu12343/-FPGA-/blob/60221c0d5f2afad23174dae58528f96bdda2fae9/docs/V11_LIVE_CHAIN.md) |
| [`ebec8a8`](https://github.com/canyu12343/-FPGA-/commit/ebec8a8086c11f97a9af7dce140c4a706a48adbd)<br>12-22 04:06 | **加快可见面定位** · 13 个文件<br>把核验过的表面结果与对应双目原图一起提供给页面。 | 查错框时对比同一帧的像素与投影，不要拿新图对旧框。 | [文档](https://github.com/canyu12343/-FPGA-/blob/ebec8a8086c11f97a9af7dce140c4a706a48adbd/docs/V11_SURFACE_PERFORMANCE.md) |
| [`3af442d`](https://github.com/canyu12343/-FPGA-/commit/3af442d14919b59cdd8bc4f36d8162cb5da6a6a5)<br>12-22 03:52 | **显示候选并检查浅俯角** · 14 个文件<br>显示片上候选区域，分析顶面过窄和光学歧义。 | 框出目标只说明有候选，仍要证明三个方向都可观测。 | [文档](https://github.com/canyu12343/-FPGA-/blob/3af442d14919b59cdd8bc4f36d8162cb5da6a6a5/docs/V11_ANGLE_STUDY.md) |
| [`83024a6`](https://github.com/canyu12343/-FPGA-/commit/83024a6bb473e6a83d5972c42531bd0eefd9a0ce)<br>12-22 03:44 | **检查两次测量是否相容** · 13 个文件<br>将两次观察的轮廓、深度和对象对应关系放在一起检查。 | 换了物体或相邻面的证据不足时拒绝合并，避免拼出错误尺寸。 | [文档](https://github.com/canyu12343/-FPGA-/blob/83024a6bb473e6a83d5972c42531bd0eefd9a0ce/docs/V11_FIXED_BENCH.md) |

## 从标定到第一次三维输出

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`39e8602`](https://github.com/canyu12343/-FPGA-/commit/39e8602109679c2375129624d834013fdaace8b6)<br>12-22 03:30 | **准备 E94 曝光控制** · 18 个文件<br>限制双目曝光调节范围，给亮部保护分配独立配置。 | 曝光问题与匹配问题分开看，先核对实际加载的固件版本。 | [文档](https://github.com/canyu12343/-FPGA-/blob/39e8602109679c2375129624d834013fdaace8b6/docs/V11_HIGHLIGHT_REVIEW.md) |
| [`a432ff2`](https://github.com/canyu12343/-FPGA-/commit/a432ff29dbe5a0a7b258cd6c694b4002c6e43dba)<br>12-22 03:09 | **验证 E93 与空桌参照** · 23 个文件<br>核对板端配置，加入空桌与相邻面拍摄检查。 | 相机或桌面改变后，应重新建立参照，不能沿用旧机位。 | [文档](https://github.com/canyu12343/-FPGA-/blob/a432ff29dbe5a0a7b258cd6c694b4002c6e43dba/docs/V11_BOARD_AND_MEASUREMENT.md) |
| [`20598df`](https://github.com/canyu12343/-FPGA-/commit/20598df5c2abc15834223a7e3a0a03ea6c9c6698)<br>12-22 02:35 | **核对 VGA 并准备 E93** · 42 个文件<br>记录已有真机结果，准备场景定位版本与两次观察合并测量。 | 单面看不到厚度时可补第二面。E93 的实板确认要看下一条。 | [文档](https://github.com/canyu12343/-FPGA-/blob/20598df5c2abc15834223a7e3a0a03ea6c9c6698/docs/V11_BOARD_AND_MEASUREMENT.md) |
| [`fd92735`](https://github.com/canyu12343/-FPGA-/commit/fd9273584e21da544012133f13403b6a5271601a)<br>12-22 02:00 | **接入 E92 工作站** · 24 个文件<br>增加标定镜像检查、现场点云和同帧量测入口。 | 启动失败先看本机标定与接收配置，不要把未标定视差标成毫米。 | [文档](https://github.com/canyu12343/-FPGA-/blob/fd9273584e21da544012133f13403b6a5271601a/docs/V11_LIVE_CHAIN.md) |
| [`b15c591`](https://github.com/canyu12343/-FPGA-/commit/b15c59162ae44705c82415ec7fa40b6f0eb500e7)<br>12-22 01:19 | **建立同输入算法对照** · 13 个文件<br>对同一开发输入比较距离、跨度和连通域检测，分开保存预测与评分。 | 比较算法时固定输入和分母，区分没找到目标和找到后尺寸不准。 | [文档](https://github.com/canyu12343/-FPGA-/blob/b15c59162ae44705c82415ec7fa40b6f0eb500e7/docs/V11_CONTEST_ACCURACY.md) |
| [`f1db7da`](https://github.com/canyu12343/-FPGA-/commit/f1db7dab5433a36b62afbb9f8797378865e1eec8)<br>12-22 01:03 | **引入 V10 标定链** · 484 个文件<br>整合几何算法、VGA 校正流水线与按 Git 交接的同机采集流程。 | 换电脑先确认是否仍是同一支架和镜头，分辨率及标定不能随意混合。 | [文档](https://github.com/canyu12343/-FPGA-/blob/f1db7dab5433a36b62afbb9f8797378865e1eec8/docs/V10_WIRED_BRINGUP.md) |
