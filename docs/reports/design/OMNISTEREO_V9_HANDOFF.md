# OmniStereo-PG200 当前联调交接单

## 先看这一页

- **交接用途**。本轮用纯双目几何优化定位、测量和三维显示，同时完成上板前的整机工程。原 [OV5640 采集安排](../../OV5640_REAL_CAPTURE_NEXT.md) 不变。没有队友的新标定或新实物照片，没有重开冻结盲测。所有带 TRAIN 的三维样例都是开发输入，绝不能替代实拍。
- **看结果**。可打开[整机 RTL 回放生成的三维箱体](../../../verification/board_test_kit/results_v9/OSC9_RTL_TRAIN_011.html)，或保留[配套记录](../../../verification/board_test_kit/results_v9/OSC9_RTL_TRAIN_011.zip)。相机可见表面来自可信 Q6 观测，长方体背面来自几何推断。物体检测、可见面质心、实物三维尺寸和体积分开评分。
- **看限制**。目前还没有证据证明 0.5～3 m 四档实拍尺寸通过率达到 95%。已有实物采集、开发合成、软件参考算法、整机 RTL、UDP 主机回环和 PDS 结果的分母完全不同。不得合并。实际测量仍需同一机位、相同分辨率的标定、同步结果与实物尺寸。
- **如何启动**。按[整机操作页](../../V9_CONTEST_STATION.md)的顺序处理同步、原图采集、整链诊断与物理标定。固件只用匹配的项目与手册，不要让串口诊断、旧版采图和新工作站共用一个协议。项目根目录为 D:\FPGA。

## 固件与证据

|用途|入口|范围|
|---|---|---|
|COM9 独立诊断|[D603](../../../verification/board_test_kit/results_v9/firmware/D603_ea7b4708a3d1.zip) · sync_pds_20261220_142930_610|诊断锁定、左右眼行差和冻结帧重放。|
|整机串口排障|[黑屏或收不到 UDP 时](../../V9_CONTEST_STATION.md#黑屏或收不到-udp-时) · [串口回放](../../V9_BOARD_INTEGRATION.md)|OSC9 固件可用 Status 旁听 COM9 的相机、HDMI 和网口状态。无 CRC、无位流编号。D603 和 OSC9 诊断均已移除图像库启动依赖。|
|VGA 标定与实物采集|[OSV8 采集包](../../../verification/teammate_field_kit/teammate_field_kit.zip) · [队友入口](../../../verification/teammate_field_kit/README.md)|UDP 52008，双目原图。完整解压到独立目录，按原分组采集。|
|首选整链诊断|[OSC9 千兆诊断包](../../../verification/board_test_kit/results_v9/firmware/OSC9_identity_7dced430879e.zip) · [gbe_pds_20261220_201058_828](../../../verification/board_test_kit/results_v9/route_gbe_pds_20261220_201058_828.json)|UDP 52010，HDMI 预览。仅在确认实际协商为千兆全双工后发送。恒等映射，calib_id 为 0。片内时序与位流摘要已核对，外部时序和真实传输待上板。|
|旧网口逻辑的整机对照|[OSC9 旧版](../../../verification/board_test_kit/results_v9/firmware/OSC9_identity_411009424828.zip) · live_pds_20261220_175229_934|存在把百兆链路当作千兆的反例。只用于复现旧行为。|
|整机功能回放|[原始报文检查](../../../verification/board_test_kit/results_v9/raw_verify_live_sim_20261220_175212_115.json) · live_sim_20261220_175212_115|仿真端覆盖完整帧、晚到、截断、丢锁、断开、行偏与非恒等映射。仿真标定编号 FADE0001 禁止用于实物。|
|独立 720p 核心|[时序与吞吐](../../V9_SILICON_EVIDENCE.md) · [选定版本复核](../../../verification/v9_verify/selected_core.ps1)|D96 Q6、II=1、9.500 ns，三个种子为 109.5530 / 108.1198 / 106.7008 MHz。HDMI 的 720p60 表示扫描格式，当前整机输入为 VGA。|
|整机时序|[千兆三种子报告](../../V9_BOARD_GBE.md) · [I/O 时序与网口修订](../../V9_BOARD_IO_REVIEW.md)|90 项片内检查通过，最小建立、保持裕量为 +1.328、+0.047 ns。28 个端口仍有到达时间提示，输入和输出 delay 约束均未补齐。实板须核查 RGMII 采样余量。|
|诊断镜像片上功耗|[种子一布线后估算](../../../verification/board_test_kit/results_v9/power_gbe_20261221_021415_151.json)|默认活动率估算约 2.72 W，置信度低。没有整板实测功率。|
|三维算法|[定位与尺寸回放](../geometry/V9_METROLOGY_REVIEW.md) · [桌面实测点云迁移](../../V9_SUPPORT_TRANSFER.md)|使用开发集比较，保留拒测、错误放行和平面误报。|
|远距与多帧|[八帧融合、棱线和取景对照](../geometry/V9_TEMPORAL_GEOMETRY.md)|同比例训练物体 2、3 m 共 80 个远距视图。模拟增加光学采样密度后原八帧内部合格为 19 → 37，全部几何检查通过且正确为 1 → 7，白盒仍为零。不切换现场相机配置。|
|手动量距|[U 后按 Y，右键选两点](../../V9_CONTEST_STATION.md#冻结点云上的两点量距) · [整机仿真画面](../../../verification/board_test_kit/results_v9/TRAIN_011_span.png)|读取同一冻结前景中的两个实测码。直线距离与自动三边、体积独立记录。按 V 保存原始前景后可逐点核验。|
|工作站联调|[80 项检查](../../../verification/board_test_kit/results_v9/host_20261221_021312_737361/result.json) · [当前软件回环](../../../verification/board_test_kit/results_v9/osc9_software_only_20261221_024109_523286.json)|80 项均通过。Windows 本机 UDP 收到 481,600 个报文，301 帧全部提交。重复的 RTL 图像仅检验接收和提交。|
|点云与定位|[可见面检查](../geometry/V9_FOREGROUND.md) · [位置复核](../geometry/V9_VISIBLE_CENTROID.md) · [片上候选与误报](../geometry/V9_FPGA_POSITION.md)|U 冻结，H 切层，O 复核位置，N 查看双目共视，V 保存原筛选。[位置例图](../../../verification/board_test_kit/results_v9/TRAIN_white_02_location.png)和[共视样例](../../../verification/board_test_kit/results_v9/TRAIN_white_00_both.png)均为离线辅助显示。|
|外部几何与盲测边界|[外部与历史基线](../../V7_EXTERNAL_AND_REAL_BENCHMARK.md) · [算法迁移记录](../../V9_GEOMETRY_TRANSFER.md)|mOSD 实际点云和 Parcel3D 开发样本分别检查几何子任务。|

### 不接板的检查

以下命令不下载、不占用串口、不改网卡。诊断包与下列工程配套。功能回放复核相同的数据通路，MDIO 测试单独覆盖网口协商和断线。压缩包解压后运行其中的 `verify.ps1` 可复核位流 SHA-256。首选诊断位流为 `7dced430879ef15df311a8eda5c52e4dcde2dd22d96912266a485891e877ee2e`。

~~~powershell
Set-Location -LiteralPath D:\FPGA
$project = 'gbe_pds_20261220_201058_828'
$functional = 'live_sim_20261220_175212_115'
pwsh -NoProfile -File verification/v9_verify/station.ps1 -Mode Check -Project $project -Functional $functional
python -s -B -X utf8 verification/v9_verify/test_phy_negotiated.py --check verification/board_test_kit/results_v9/phy_test_20261220_200925_670155.json
~~~


### 720p 内核复核范围

- [种子一](../../../verification/board_test_kit/results_v9/timing/20261220_120744_850_s1.json)、[种子二](../../../verification/board_test_kit/results_v9/timing/20261220_183008_151_s2.json)、[种子三](../../../verification/board_test_kit/results_v9/timing/20261220_183008_151_s3.json)的慢角建立裕量分别为 +0.372 / +0.251 / +0.128 ns。18 项多角建立、保持与脉宽检查均合格。资源范围为 94,344～94,982 个物理 LUT、76,208～76,214 个 FF、319～322 个 DRM 网格、432 个 APM，LUTM 为 0。外部接口需分别核验。
- [30 帧吞吐记录](../../../verification/board_test_kit/results_v9/A3_20261220_120744_378/vs_v8_20261220_183008_151.json)保留每帧 942,167 周期、CRC 与计数器对照。每帧有效像素 921,600，接纳效率 97.82%，100 MHz 对应核内 106.14 帧/秒。输入来自测试台。
- 运行 `python -s -B -X utf8 verification/v9_verify/report_silicon.py` 交叉验证 16 份布局记录、10 组源文件与回放的关联、4 套回放。另运行 `pwsh -NoProfile -File verification/v9_verify/selected_core.ps1` 复核本次选定版本。
- 全工程严格开关 `report_silicon.py --final` 仍会指出一项无布局记录。早期重复排队的 20261220_144214_180（本机 `.sim_out/pds_v9/20261220_144214_180/status.log`） 在 PDS 启动前被搁置，保留了源码与回放关联。已将此快照与真正运行的两份快照核对，96 个文件逐字节相同，另一个 Tcl 脚本只有绝对源目录不同。保留该条目并独立标出，未计作第四个种子，未放宽原全量门槛。
