# 工作站、片上 XYZ 与光学验证

[变更总览](../../CHANGELOG.md) · [文档导航](../README.md) · [较早阶段](04-field.md) · [较新阶段](06-display.md) · [查看整段差异](https://github.com/canyu12343/-FPGA-/compare/c99b42949af08cc8860571d38c3235837cb01695...3771e6ea26227a02c347ef1a0843db46f13a5bfb)

2026-12-23 · 28 次提交 · 北京时间 · 新提交在前

工作站开始保留读数来自哪一帧、哪一面、哪一种坐标通路的证据。E99 引入片上 XYZ。E97 开发回放仍然使用当时保存的输入。

**接手时先看**　改接收器时先核对报文和完整帧，再核对几何结果。改几何时用同一份输入比较，保留拒测、错误关联和不可见边。

[工作站操作](../V11_CONTEST_STUDIO.md) · [片上 XYZ](../reports/board/V12_HW_XYZ.md) · [PC 源码](../../software/host_pc/README.md)

点击短哈希看该次改动，右栏打开当时的文件快照。文件数来自 Git 对该提交的统计。复核建议用于交接，历史结论以对应版本的记录为准。

## 实物误差与显示依据

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`3771e6e`](https://github.com/canyu12343/-FPGA-/commit/3771e6ea26227a02c347ef1a0843db46f13a5bfb)<br>12-23 14:57 | **加入四点人工复核** · 54 个文件<br>用同帧的四个像素检查可见边，改进新曝光重试和不可信表面否决。 | 人工操作结果单独报告，不计入自动检出或自动三边达标。 | [文档](https://github.com/canyu12343/-FPGA-/blob/3771e6ea26227a02c347ef1a0843db46f13a5bfb/docs/V13_OPERATOR.md) |
| [`262c5ac`](https://github.com/canyu12343/-FPGA-/commit/262c5ac80d96cf0f3494f8626e62968afd9a3fff)<br>12-23 14:37 | **结合 E99 显示与遥测** · 3 个文件<br>将 HDMI 预览信息、双摄采集和候选区域遥测放到同一现场核对流程。 | 先确认版本和帧来源，再判断是传感器、发包还是物理显示的问题。 | [文档](https://github.com/canyu12343/-FPGA-/blob/262c5ac80d96cf0f3494f8626e62968afd9a3fff/docs/V13_HDMI_FIELD.md) |
| [`ca32125`](https://github.com/canyu12343/-FPGA-/commit/ca32125757415ec8bf93df3633716dc84023db76)<br>12-23 13:06 | **检验反向渲染方案** · 11 个文件<br>比较双目轮廓投影、表面明暗和接触约束对尺量误差的影响。 | 画面拟合更贴合仍可能量错，保留六面基准供比较。 | [文档](https://github.com/canyu12343/-FPGA-/blob/ca32125757415ec8bf93df3633716dc84023db76/docs/V13_INVERSE_RENDERING.md) |
| [`07f2a79`](https://github.com/canyu12343/-FPGA-/commit/07f2a79bc21a055e314dc216199d0958b20cf76e)<br>12-23 12:00 | **连接片上点与双眼像素** · 42 个文件<br>追踪报文槽、视差、两眼坐标与三维点的关系，检查不可用时的处理。 | 点选时核对不同显示来源，不用软件估计冒充 FPGA 原生坐标。 | [文档](https://github.com/canyu12343/-FPGA-/blob/07f2a79bc21a055e314dc216199d0958b20cf76e/docs/V13_SURFACE_POINTS.md) |
| [`ba26641`](https://github.com/canyu12343/-FPGA-/commit/ba26641aa528fd22830ea0bd0af2ac4acb965df5)<br>12-23 11:41 | **比较三次换角度测量** · 8 个文件<br>各姿态独立估计，检查能否共享同一物体的尺寸并排除错误关联。 | 每次都有完整几何依据后才能合并，不能用另一个箱子补缺失边。 | [文档](https://github.com/canyu12343/-FPGA-/blob/ba26641aa528fd22830ea0bd0af2ac4acb965df5/docs/V13_MULTIVIEW.md) |
| [`acbb9e4`](https://github.com/canyu12343/-FPGA-/commit/acbb9e4a791d303c7ffef471e4f1bef07f149831)<br>12-23 10:42 | **切分 OSC9 发送头负载** · 9 个文件<br>对 125 MHz 网口发送路径做寄存器调整，按三个同种子对照工程检查时序。 | 这是布局布线试验，不能据此更新实板帧率。 | [文档](https://github.com/canyu12343/-FPGA-/blob/acbb9e4a791d303c7ffef471e4f1bef07f149831/docs/V13_TX_TIMING.md) |
| [`5632822`](https://github.com/canyu12343/-FPGA-/commit/563282214eade7fca89484ce0c7385bac729e70f)<br>12-23 10:32 | **增加地面配准与末帧点检查** · 20 个文件<br>结合双眼地面配准和末帧 Q6 局部支持，核对空场参照是否仍有效。 | 同组 21 个有箱场景中 19 个找到地面，14 个另有末帧表面点。两者都不能代替三边成功数。 | [文档](https://github.com/canyu12343/-FPGA-/blob/563282214eade7fca89484ce0c7385bac729e70f/docs/V13_GROUND.md) |
| [`954bb55`](https://github.com/canyu12343/-FPGA-/commit/954bb55012fd28e7ca9c3ff8419806139e26bef6)<br>12-23 09:50 | **试验双目独立轮廓** · 12 个文件<br>在封存的开发输入与仿真反例上分别寻找竖边并恢复尺寸。 | 这条实验未改线上默认算法，比较时要保留错误候选和漏检。 | [文档](https://github.com/canyu12343/-FPGA-/blob/954bb55012fd28e7ca9c3ff8419806139e26bef6/docs/V13_SILHOUETTE.md) |
| [`3f752ef`](https://github.com/canyu12343/-FPGA-/commit/3f752ef3718f1fa867d7546e622b48f4cec566c1)<br>12-23 09:08 | **复审重选可见面** · 11 个文件<br>在同一组走廊实物和 RTL 对照上检查重新选面后的结果。 | 部分样本改善但另有退化，保留六面方案作为对照基准。 | [文档](https://github.com/canyu12343/-FPGA-/blob/3f752ef3718f1fa867d7546e622b48f4cec566c1/docs/V13_OPTICAL_AUDIT.md) |

## 多视角、误识反例和传输

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`cd0fe52`](https://github.com/canyu12343/-FPGA-/commit/cd0fe52d2140ad9aa72e561193d6a1591deb0e6f)<br>12-23 09:02 | **比较三条接收路径** · 7 个文件<br>在同机 E99 真板上比较接收器与突发丢包，试验没有更改驱动设置。 | 保留 direct 默认方式。IOCP 当时少缺几帧，同时出现更长排队和更少分析帧。 | [文档](https://github.com/canyu12343/-FPGA-/blob/cd0fe52d2140ad9aa72e561193d6a1591deb0e6f/docs/V13_RECEIVER.md) |
| [`e5d7c03`](https://github.com/canyu12343/-FPGA-/commit/e5d7c03f0490650bac8d80e512153606a00d496d)<br>12-23 08:30 | **加入主动棋盘核验** · 12 个文件<br>支持使用实测格距检查双目标定和片上视差，由操作者发起取样。 | 备查角点不等于更新生产标定，切换前仍需核对镜头和成像模式。 | [文档](https://github.com/canyu12343/-FPGA-/blob/e5d7c03f0490650bac8d80e512153606a00d496d/docs/V13_FIELD_GAUGE.md) |
| [`53d8ccf`](https://github.com/canyu12343/-FPGA-/commit/53d8ccf11e1f34fa6917ef145206f992adaf8da2)<br>12-23 07:56 | **检查实时与回放来源** · 8 个文件<br>覆盖点云断流和切换模式，核对显示中的帧身份。 | 切到离线页时应清楚标明来源，回到现场后重新取得有效帧。 | [源码](https://github.com/canyu12343/-FPGA-/blob/53d8ccf11e1f34fa6917ef145206f992adaf8da2/docs/v11_verify/live_xyz.cjs) |
| [`aef72f5`](https://github.com/canyu12343/-FPGA-/commit/aef72f51274771c76b84632e938da597994cf355)<br>12-23 07:47 | **复核 E99 三种子** · 8 个文件<br>核对三个工程的结果，记录双立面方向和角度求解中的反例。 | 时序与精度分别报告。角度实验没有直接切为现场默认方案。 | [文档](https://github.com/canyu12343/-FPGA-/blob/aef72f51274771c76b84632e938da597994cf355/docs/V12_MORNING.md) |
| [`c1af13c`](https://github.com/canyu12343/-FPGA-/commit/c1af13c527384a9d302355b0e2236220bfd9c03b)<br>12-23 07:25 | **拒绝印刷假角** · 12 个文件<br>增加双眼外侧区域检查，公布完整压力矩阵及阴性对照。 | 同时核对真实边是否保留、平面印刷是否误触发。 | [文档](https://github.com/canyu12343/-FPGA-/blob/c1af13c527384a9d302355b0e2236220bfd9c03b/docs/V12_CHALLENGE.md) |
| [`d32b05d`](https://github.com/canyu12343/-FPGA-/commit/d32b05d4b47b94668dd91e5e3f92788ffd3ad650)<br>12-23 07:11 | **覆盖 832 帧压力测试** · 6 个文件<br>复现硬件匹配压力输入，保留独立几何对照和用于推翻错误结果的反例。 | 按场景和帧分别统计，832 帧不代表 832 个独立实拍箱子。 | [源码](https://github.com/canyu12343/-FPGA-/blob/d32b05d4b47b94668dd91e5e3f92788ffd3ad650/docs/v11_verify/handling_contact_score.py) |
| [`8598826`](https://github.com/canyu12343/-FPGA-/commit/85988263fec782ff2f2328039c916ac81e256930)<br>12-23 06:56 | **复查墙面与地面** · 29 个文件<br>增加独立几何检查和同一物体换角度复测。 | 多次观测的关联要能证实。开发对照不能作为正式盲测成绩。 | [文档](https://github.com/canyu12343/-FPGA-/blob/85988263fec782ff2f2328039c916ac81e256930/docs/V12_REPEATED_MEASUREMENT.md) |

## 从硬件坐标到六面复核

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`24bf04b`](https://github.com/canyu12343/-FPGA-/commit/24bf04b3fd277f381461290afb68c7bec625dc96)<br>12-23 06:22 | **验证点云中断处理** · 20 个文件<br>检查 E99 点云断流、恢复和呈现，并增加本地多距离检视报告。 | 暂停或数据断开时检查帧归属，防止把旧点云套到新图像上。 | [文档](https://github.com/canyu12343/-FPGA-/blob/24bf04b3fd277f381461290afb68c7bec625dc96/docs/V12_HW_XYZ.md) |
| [`49c7fac`](https://github.com/canyu12343/-FPGA-/commit/49c7fac17eb8431ccffe4208dc8389c5a14b3279)<br>12-23 06:09 | **比较光学尺度误差** · 7 个文件<br>在相同初值上检查尺度、物理校正射线与双目消失方向。 | 同一批输入、缺失处理和评分条件才能隔离每个假设的效果。 | [文档](https://github.com/canyu12343/-FPGA-/blob/49c7fac17eb8431ccffe4208dc8389c5a14b3279/docs/V12_OPTICAL_TESTS.md) |
| [`dd375cd`](https://github.com/canyu12343/-FPGA-/commit/dd375cddf5a07b65794c8cbf29c40e213c7bf7ea)<br>12-23 05:13 | **加入 XYZ 通道与六面复核** · 47 个文件<br>把片上坐标放入报文槽，引入六面几何复核与装箱试算。 | 区分实测面和推断边。装箱结果依赖输入尺寸，不能独立验证精度。 | [文档](https://github.com/canyu12343/-FPGA-/blob/dd375cddf5a07b65794c8cbf29c40e213c7bf7ea/docs/V12_SIX_PLANES.md) |
| [`3c4b709`](https://github.com/canyu12343/-FPGA-/commit/3c4b709d1fed8835b70b15dedd3c2523c3d12a65)<br>12-23 04:48 | **增加遮挡和边界审核** · 13 个文件<br>自动建模和静置复核共同检查两眼中的轮廓、裁切和前景遮挡。 | 只在单眼完整的物体可能被拒测，排查时须查看双目对应边。 | [文档](https://github.com/canyu12343/-FPGA-/blob/3c4b709d1fed8835b70b15dedd3c2523c3d12a65/docs/V12_STEREO_GUARD.md) |
| [`c8790d6`](https://github.com/canyu12343/-FPGA-/commit/c8790d686c5dc07969bcfa0f5f490d798dac9bb8)<br>12-23 04:15 | **拆开几何与匹配误差** · 25 个文件<br>用 E98 RTL、双目光学数据和反例检查三维估计，保留两项被负例否决的方案。 | 先判断理想几何能否求解，再查真实匹配是否提供了所需证据。 | [文档](https://github.com/canyu12343/-FPGA-/blob/c8790d686c5dc07969bcfa0f5f490d798dac9bb8/docs/V11_MATCHING_RIG.md) |
| [`e1e133e`](https://github.com/canyu12343/-FPGA-/commit/e1e133e3c0ae97bf09953a97528fd405125180e2)<br>12-23 03:58 | **核对片上定位点** · 11 个文件<br>用同一曝光在左右校正图中复投影硬件 XYZ 锚点。 | 可见面上的位置与箱体中心含义不同，核查时看像素、深度和帧号。 | [文档](https://github.com/canyu12343/-FPGA-/blob/e1e133e3c0ae97bf09953a97528fd405125180e2/docs/V11_LOCATION_PROOF.md) |

## 分离实时和回放入口

| 提交与时间 | 具体改动 | 对队友的影响与复核重点 | 当时版本 |
|---|---|---|---|
| [`a5d6cc8`](https://github.com/canyu12343/-FPGA-/commit/a5d6cc814ea0254a89ee80e5379657509903bdd0)<br>12-23 03:11 | **增加四档实拍巡览** · 6 个文件<br>可依次查看不同距离、三维依据、拒测和空场样本。 | 展示时同时保留失败案例，避免把开发回放当成实时识别。 | [文档](https://github.com/canyu12343/-FPGA-/blob/a5d6cc814ea0254a89ee80e5379657509903bdd0/docs/V11_TOUR_AND_CHECKS.md) |
| [`f59acf8`](https://github.com/canyu12343/-FPGA-/commit/f59acf8a7a4bd4869bffbc35d085b426da68bde2)<br>12-23 03:02 | **显示极线残差** · 9 个文件<br>将光学估计的上下偏差与硬件时序遥测同时展示。 | 图像上残留的像素偏差与两台传感器的采集时间差需要分别排查。 | [用例](https://github.com/canyu12343/-FPGA-/blob/f59acf8a7a4bd4869bffbc35d085b426da68bde2/docs/v11_verify/contest_studio.py) |
| [`0c12ab3`](https://github.com/canyu12343/-FPGA-/commit/0c12ab3fd65bfc188d873450780a3c8550ad07ab)<br>12-23 02:29 | **缩短姿态首次求解** · 14 个文件<br>批处理同一组八帧输入，加快获取长方体姿态，并持续核对当前帧。 | 比较首次建模用时和后续跟踪耗时，同时记录是否加载了匹配的本地加速库。 | [文档](https://github.com/canyu12343/-FPGA-/blob/0c12ab3fd65bfc188d873450780a3c8550ad07ab/docs/V11_FAST_START.md) |
| [`8208508`](https://github.com/canyu12343/-FPGA-/commit/8208508be59a39fbcc5b7da759c9161e9052069e)<br>12-23 02:02 | **核验 E98 实机** · 10 个文件<br>实板检查邻域一致性，并提示如何让相邻面进入有效观测。 | 当时黑盒正面两边可量，厚度仍不可靠。不可写成完整三边通过。 | [文档](https://github.com/canyu12343/-FPGA-/blob/8208508be59a39fbcc5b7da759c9161e9052069e/docs/V11_E98_ACCEPTANCE.md) |
| [`48291ef`](https://github.com/canyu12343/-FPGA-/commit/48291effb3f76a428bfb3384c0df29cf9da57b7b)<br>12-23 01:47 | **引入无空桌重建** · 22 个文件<br>从双目观测生成箱体，再用当前曝光验证，回放前核查来源。 | 撤掉参考物后仍要重新建立几何证据，不能沿用已知纸箱尺寸。 | [文档](https://github.com/canyu12343/-FPGA-/blob/48291effb3f76a428bfb3384c0df29cf9da57b7b/docs/V11_AUTOMATIC_SOLIDS.md) |
| [`fca42c6`](https://github.com/canyu12343/-FPGA-/commit/fca42c66347b0719a296c9eb2354c56d0c90f2f1)<br>12-23 01:03 | **建立比赛工作站** · 18 个文件<br>加入现场跟踪、已标定的三维页面与独立开发回放入口。 | 现场和回放的数据来源要在演示中明确显示，离线材料不会随着克隆仓库自动到位。 | [文档](https://github.com/canyu12343/-FPGA-/blob/fca42c66347b0719a296c9eb2354c56d0c90f2f1/docs/V11_CONTEST_STUDIO.md) |
