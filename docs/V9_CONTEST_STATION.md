# PG200 比赛整机操作与证据说明

本页用于板卡接线、诊断和展示。正式采集沿用[原交接单](OV5640_REAL_CAPTURE_NEXT.md)，不改变分组、尺寸记录或拍摄数量。当前没有新 VGA 实拍成绩。设备、线材、棋盘格和实物都需要现场确认。[方向一原题](https://univ.ciciec.com/ziguang-tongchuang.html)的主要得分项要求区分硬件深度、目标检测、尺寸、时间以及三维显示。

## 先选正确的镜像

|用途|固件、接口|可验证内容|不能据此认定|
|---|---|---|---|
|同步诊断|[D603 固件包](../verification/board_test_kit/results_v9/firmware/D603_ea7b4708a3d1.zip) · COM9 921600|双眼锁定、行差、独立冻结重放|实时视频或实物测量|
|队友原图采集|[OSV8 工作包](../verification/teammate_field_kit/teammate_field_kit.zip) · UDP 52008|原始左右 VGA、棋盘格和箱体采集|片内 D96 深度|
|整链诊断|[OSC9 千兆诊断包](../verification/board_test_kit/results_v9/firmware/OSC9_identity_7dced430879e.zip) · UDP 52010 与 HDMI|左右原图、经过恒等映射的双图、硬件 Q6、无效率、伪彩色|物理校正、毫米值、避障距离和点云|
|正式整机|OSC9 physical · UDP 52010 与 HDMI，COM 可选|审核通过的同机位 VGA 标定绑定后，启用深度读数、测量、定位、点云、预警与延迟回执|单凭标定或仿真证明测量精度|

一次只能在 SRAM 中运行一个镜像。D603 与 OSC9 的串口格式不同。旧 OSV9 使用 52009，不能接 OSC9 工作站。新整机采用 gbe_pds 工程，含帧交接修复和千兆全双工判定。早期 contest_pds 和 live_pds 只保留为回归对照。严禁将仿真配置 FADE0001 用于实物。

## 到货前可以检查

从工程根目录执行。以下命令只校验文件或准备主机接收器，不连接开发板。

~~~powershell
Set-Location D:\FPGA
python -s -B -X utf8 software/host_pc/contest_native_v9.py --build
pwsh -NoProfile -File verification/v9_verify/station.ps1 -Mode Check -Project sync_pds_20261220_142930_610
pwsh -NoProfile -File verification/v9_verify/bench.ps1 -Mode Check
pwsh -NoProfile -File verification/v9_verify/station.ps1 -Mode Check -Project gbe_pds_20261220_201058_828 -Functional live_sim_20261220_175212_115
~~~

接收器只在 Windows x64 下使用随项目构建的 DLL，文件名含源码摘要，加载时核对二进制摘要。未通过检查时给出错误。正式入口不读取离线帧，也不在网络中断后生成模拟输出。

## 到货后按顺序联调

1. 先确认板端 HDMI **输出**，用大头 HDMI 线和匹配便携屏输入口的转接头连接，便携屏另供电并选择 HDMI 信号源。开发板和电脑通过 Cat6 直连，扩展坞网口需确认实际协商为千兆。HDMI 直连屏可单独预览。上位机同屏、交互测量和点云需要网口。
2. 沿用[直连说明](OMNISTEREO_V8_BRINGUP.md)的隔离网段。板端 192.168.77.2 发受限广播，电脑实验网卡 192.168.77.1/24，网关和 DNS 留空。OSC9 接收端与源端口都是 UDP 52010，OSV8 使用 52008。不要接入公共局域网。脚本不修改网卡、防火墙或系统设置。可以用 Get-NetAdapter 和 Get-NetIPAddress 检查。没有 ping 应答不能说明视频路径失败。
3. 使用 D603，可先独立核对同步。只在选择了正确固件、连接隔离专线或拔下网线、扫描到唯一目标器件后使用 Load。该动作会替换 SRAM 内现有逻辑。没有写 Flash 的步骤。串口接收时先关闭其他占用 COM9 的程序。按板上逻辑复位键重启实验，不能断电丢失 SRAM 配置。
4. 用 OSV8 运行原始预览和标定工作。左眼遮挡验证左右顺序，文字验证正像。相机模式、安装姿态、分辨率或左右眼顺序变化都要重新核对标定。**禁止将 160×120 的标定简单放大到 VGA。**
5. 再用 OSC9 诊断固件确认网口及 HDMI。同一项操作只开一个接收进程。先运行 30 秒无界面的 Record，再开 Live 检查主屏操作。记录失败时保留原报告，修复后另存新一轮。最后使用来自实测 VGA 标定的物理镜像。

~~~powershell
$sync = "sync_pds_20261220_142930_610"
pwsh -NoProfile -File verification/v9_verify/station.ps1 -Mode Load -Project $sync -IsolatedCable
pwsh -NoProfile -File verification/v9_verify/station.ps1 -Mode Sync -Project $sync -Port COM9 -Seconds 60
~~~

D603 检查 300 对连续锁定帧，原始行偏不超过 7/16 行，15 次相同冻结图硬件重放均输出 19,200 点且校验值一致。任一溢出、坏包或丢锁按失败记录。OSC9 传输门槛另计，要求每帧左右偏差不超过一行。D603 仿真跑了部分重放，不具备实拍 300 对的证据。

## 整机启动

项目名和功能仿真目录应取自同一份[交付记录](reports/design/OMNISTEREO_V9_HANDOFF.md)。下例选择恒等映射诊断工程。脚本只有显式选择 Load 才执行下载。网口控制器版本、PHY 读回和管脚时序的适用条件见[板级信号复核](V9_BOARD_IO_REVIEW.md)。

~~~powershell
$project = 'gbe_pds_20261220_201058_828'
$functional = 'live_sim_20261220_175212_115'
$run = @{
    Project = $project
    Functional = $functional
}
& ./verification/v9_verify/station.ps1 -Mode Check @run
& ./verification/v9_verify/station.ps1 -Mode Load -IsolatedCable @run
# 可选。只收状态，不发串口指令，不要求已插网线。
& ./verification/v9_verify/station.ps1 -Mode Status -Port COM9 -Seconds 15 @run
& ./verification/v9_verify/station.ps1 -Mode Record -Seconds 30 @run
& ./verification/v9_verify/station.ps1 -Mode Live @run
~~~

### 黑屏或收不到 UDP 时

在运行 OSC9 固件的板子上先看 HDMI。按住 C23 对应的按键可强制显示彩条，松开后恢复预览。C22 是复位键。只接屏幕时，无网线不会阻止预览发布。没有新画面时逻辑也会自动切回彩条。彩条能显示仅说明部分显示通路工作。

用上面的 `station.ps1 -Mode Status` 旁听 921600 波特的 A5 39。OSV8 使用的 `bench.ps1 -Mode Status` 只识别 A5 38，独立同步版用 D6 03。三个入口不可混用。等待 Status 结束后再打开带 Witness 的工作站。

|观察|优先检查|
|---|---|
|`current` 为空|没有三条连续且新鲜的配对报告。先检查 COM 号、占用和镜像。只有两路相机形成配对才有状态包，沉默也可能是相机未起流。切换 D603 可进一步查同步。|
|`init_errors` 非空或 `pipeline` 为假|看相机 1/2 应答、SCCB 超时与寄存器读回。结合原始 `dt_cyc` 和 `dline` 区分相位问题。后者已经取整，不能替代 D603 的行周期测量。|
|`hdmi_error` 为真或 `hdmi_init` 为假|检查 MS7210 配置和共享复位。初始化完成也要检查屏幕供电、HDMI 输入源和转接头。|
|`preview` 为假|检查近帧更新、相机行缓存溢出及预览跳帧。任一历史跳帧都能使这个标志持续为假。|
|`link_gate` 为假|只看 HDMI 可以继续。需要 UDP 时检查直连网口协商、线缆和 PHY 配置。放行也要用 Record 检查主机是否收齐有效帧。|

输出保存在 `verification/board_test_kit/results_v9/status_时间戳`，包含原始字节、摘要及预期固件。状态包无 CRC，也不带位流编号。最近连续三条、末包距读取结束不超过 0.30 秒时才显示当前值。退出码 0 只表示收到上述报告，即使报告中含错误也保留原值。退出码 2 可能是报告不足、过期或参数不合法。过期前的最后值单列为 `last_observed`。本地诊断不能证明实物尺寸、真实网口帧率或屏幕已点亮。详见[信号来源与模拟输入](V9_BOARD_INTEGRATION.md)。

### 切换到同机位实测标定

必须使用通过审核的 `verification/teammate_field_kit/captures/calib_…/calib_640x480.json` 原件及对应的 `verification/teammate_field_kit/CAPTURE_AUDIT_REPORT.md`。用 [gbe_v9/build.ps1](../hardware/pds_board_vga64/gbe_v9/build.ps1) 的 `-Calibration` 和 `-Audit` 指定这两个文件。为该版本指定新的非零 `-Epoch`，按校正跨度选择 `-Rows` 的 16、32 或 64，分别用 `-Seed` 构建并核验。左右眼顺序来自标定。诊断版中没有这些 ROM 数据，单独给它加 `-CaptureAudit` 会被拒绝。

每个物理工程都要重新运行 `report_station_pds.py` 和 `check_pin_times.py` 并核对校正表及资源。选定工程后用其目录名替换上例的 `$run.Project`，另设 `$run.CaptureAudit = 'verification/teammate_field_kit/CAPTURE_AUDIT_REPORT.md'`。核实 Check 结果为 `OSC9_physical`、校准号与机位一致后，再按 Load、Record、Live 顺序操作。独立点云窗口与延迟回执使用 `& ./verification/v9_verify/station.ps1 -Mode Live -Cloud -Continuous -Witness -Port COM9 @run`。标定后仍须实物验收。

## 现场怎么读数

标定版会话保存为 OSC9-5。八帧静态测量必须先通过原先的全图运动检查，再检查左右眼各自的目标区域。任一眼在任意两帧间的局部拟合角点跨度超过 0.35 px，或局部运动不确定度过大，界面保留画面并撤销尺寸。单次输出只对应其帧号，不可拿上一组尺寸填充。参见[局部运动反例和回归](reports/geometry/V9_METROLOGY_REVIEW.md)。校准号为零的诊断版没有毫米量测功能。

上位机使用真实 RTL 仿真报文离屏渲染的诊断预览（本机 `.sim_out/v9/osc9_preview.png`）

图内的箱体来自开发测试向量。四幅灰度图与深度图属于同一帧，棋盘状纹理来自模拟场景。图中的采集帧率留空，标定号为零时只给出像素视差。该图不能用于替代现场展示。

|操作|画面与记录|
|---|---|
|左键单击深度区，方向键或 I/J/K/L 微调|精确追踪 640×480 的任一左目校正像素。提供原始 Q6 视差、Z 轴距离、相机坐标和斜距。无效、填充或低可信像素不输出毫米值。|
|C|切换 Turbo、Viridis、Inferno。调色不修改原始数值。|
|E|对当前帧四幅图独立提取 9×6 内角点。无人工平移校正，保留每个对应角点的纵向偏差，汇总校正前后偏差、RMS、中位数、P95 和最大值。未检出、棋盘方向不明、眼序错误或恒等网格均不能作为有效物理标定证据。|
|P、鼠标拖拽、滚轮、G、R|启停独立点云窗、旋转、缩放、将当前可信点设为旋转中心、复位。点云只由板端视差反投影，X 向右、Y 向下、Z 向前。显示裁剪为 120–4500 mm。|
|M / F / T|当前单帧、连续 8 帧静态融合、连续单帧测量。多帧需同标定和连续时间戳，运动检测失败则拒测。尺寸卡片单独标注样本号，禁止把旧几何框贴到新图像。|
|U|主屏检出可信目标时，冻结该帧的局部前景点云，再按 U 回到实时点云。即使尺寸拒测也可用。这里只提供带原始 Q6 的可见点。没有推断表面、箱体中心、长宽高或体积。|
|B|在测量通过后切到冻结拟合视图，显示对应点云与三维线框。再按 B 回到实时点云。八帧结果只叠在该组末帧，标题注明帧号。主屏和收包保持实时，丢锁或断流时清空。|
|H|在 U 冻结的前景视图内循环查看原筛选、含弱纹理、局部平面一致三层。蓝色为原筛选，黄色为额外的低纹理观测。这个双色标识只在第二层使用。V 始终保存原筛选和原帧。|
|U 后按 N|后台对照左右相机对同一面的可见性，只显示通过检查的原始视差点。证据不足会保留当前点层。再按 N 取消或返回原筛选。不会把临时几何作为尺寸结果或写进 V 的点云。详见[可见面复核](reports/geometry/V9_FOREGROUND.md)。|
|U 后按 O|在原前景图上比较原始定位与面积加权的可见面中心。蓝圈表示原始位置，黄十字为复核读数。证据不足不给第二坐标。V 保存后可从原包重算，见[位置复核](reports/geometry/V9_VISIBLE_CENTROID.md)。|
|B 后按 H|在冻结拟合视图切换全景与物体可见表面。表面模式只显示末帧内满足投影、深度、置信度与局部桌面检查的点，不填补遮挡。|
|V|在 U 视图中保存当前冻结的原始帧和 foreground.ply。在 B 视图中保存整组原始帧、末帧点云、可见表面、拟合框、推断实体与可旋转的 view.html。报告给出对应帧号。同一组不会重复写。|
|S|保存当前主屏完整 7 字节元组、元数据和哈希。实测标定有效时另存可信原始点的二进制 PLY。冻结拟合期间也以主屏为准。|
|Esc|关闭窗口并写完整会话报告。|

主屏左下图显示蓝绿框和**可见面质心**。这来自当前 FPGA Q6 与双眼灰度的几何一致性检查。右下尺寸卡片的 XYZ 属于**完整长方体拟合中心**。硬件 CCL 的坐标作为候选单独记入帧证书，桌面也可能连成一片，不能拿全图候选宣称找到了箱体。三个坐标定义必须分开。尺寸估计使用现有纯几何求解器，计量门禁或求解器拒绝时显式给出原因。

新版本在测量结果中保留来源。q6_component 代表可信的强连通域，two_eyes_q6_ring 代表经双目纹理和局部桌面高度差共同复核。会话报告分别记录定位尝试、检出、两眼复核检出与拒测。详情见[定位、点云与尺寸对照](reports/geometry/V9_LOCATOR_METROLOGY.md)。两眼复核只检验目标是否站在桌上，毫米坐标仍由 FPGA 视差计算。

板端 HDMI 以 1280×720p60 时序扫描。左、右半区分别显示左目校正灰度和伪彩视差，片内显示缓存为 320×240 采样，灰度 4 位、色阶索引 5 位，再按整数倍展开。展示刷新率和独立双目帧率分开。屏幕不需要电脑转发，PC 点云窗口则可以移到第二块显示器。要让同一块便携屏显示 PC 窗口，需切换到电脑视频输入。

## 同一时钟核验定位延迟

物理镜像可以加 -Witness -Port COM9。COM9 与网口同时工作，USB 只传短报文。启用前先释放串口。

1. 主机算出本帧可见面坐标并写入动作日志后，发送 16 字节标记。选择串口后先被动核对连续两条 A5 39 健康状态，未识别则不发标记。旧 20 字节状态包无 CRC，仅用于端口检查。
2. FPGA 的只读旁路检查 A5 3A 的 CRC16、已提交帧号和左眼时间戳低 32 位。只在最近四个索引槽、200 ms 内允许一次响应。应答 A5 3B 返回 64 位到达时刻，带独立 CRC16。它没有更改相机参数、帧准入或预警的接口。
3. dt = 左眼 VSYNC − 右眼 VSYNC。报告的上界为 1000 × (回执时刻 − 左眼时刻 + max(dt,0)) / 27,000,000 ms。两个硬件时刻用 64 位模差。这个数字含传输、主机排队、几何计算和 USB 回程，起点是公共时钟记录到的第一路 VSYNC。它不覆盖此前曝光或之后液晶扫描。PC 收到最后一包至坐标就绪、主机算法耗时、板端 CCL 和深度到 LED 提交均另外记录。不能直接相减两台机器的绝对时钟。
4. 统计同时给出检测数、标记数、有效回执数、丢失原因、上界中位数、P95 和最大值。没有同帧回执时，端到端数据保持为空。上界不等于端到端精确测量值。

## 报文和现场判定

双目原图、双目校正图、Q6 低高字节和置信度按每像素 7 字节打包。640×480 一帧有 1,600 个数据报，每包 192 组像素、32 字节头及 64 字节证书区。前 1,599 包的证书区为零。末包在两眼末行、硬件深度、CCL、告警和各分支完成后才允许提交。收到破损帧的前缀不能显示完整画面。按每包 1,494 字节线路数据及最小 12 字节间隔，30 帧每秒约占 578.304 Mbit/s。带宽估算不能代替实测。

- 完整会话从首个可重组的帧开始，到退出为止。保留启动半帧计数。至少 301 帧且板端跨度不小于 10 秒，采集均值至少 30 fps，主机接收至少 29.5 fps。拒绝帧号断档、CRC 和元数据错误、超行偏、超时及 CCL 分支错误。按整段给出无效率和计量剔除率。最后一次有效画面超过 0.3 秒就清空。
- FPGA 用可信 Q6 计算最近 Z 和五个方向的支持数。两档门限为 600 和 1200 mm，每扇区至少 24 票。全帧可信点不足 4,096、若干状态异常或结果过期时不能显示安全。LED 低三位依次为 100 危险、010 注意、001 清晰、110 未知、000 未标定。深度到 LED 提交门限为 50 ms，必须另看实灯响应。
- 接收报告保存在 verification/board_test_kit/results_v9/station/OSC9_时间戳。profile.json、frames.jsonl、actions.jsonl 和 summary.json 分别保存配置、帧证书、操作结果和总计。firmware_expected.json 只表明选定镜像，不是板卡读回。连接断开不得补帧或退回软件视差。没有实物真值时，field_accuracy_verified 保持 false。
- V 保存的 fit_* 子目录有 model.json、1 或 8 对原始 .osc9 及 .json、observed.ply、surface.ply、fit.obj、inferred.obj 和 view.html。坐标原点在左相机，X 向右、Y 向下、Z 朝前，单位毫米。前两个 PLY 分别包含末帧场景点和有原始 Q6 支持的物体可见表面。两个 OBJ 分别展示拟合线框和推断实体，背面不算深度观测。双击 view.html 可离线查看表面并点选顶点。详见[模型文件与证据](reports/geometry/V9_LOCATOR_METROLOGY.md)。
- 可用下列命令复核一个目录。复核项包括日志文件摘要、时间戳、帧率、点选所属帧、每次测量的全部原始帧标识、八角点之间的 28 个距离、体积单位、回执 CRC16 和保存帧的负载 CRC32。对 V 导出的模型，复核还会逐点重算 PLY、核对 OBJ 与校正图八角投影。未按 S 或 V 保存的像素不能从证书恢复。文件摘要只能发现内容不一致，不能单独认证拍摄来源。

~~~powershell
python -s -B -X utf8 software/host_pc/contest_audit_v9.py <整段会话目录>
~~~


### 对弱连通域加做同排桌面复核

当前定位实现为 `q6_compete_v9.8`，会话版本仍为 OSC9-5。对需要平面确认的弱响应，新版增加 `row_test`，记录原框、左右条带支持与最后选择。只有两侧桌面都无法支持原起伏、另一个分离轮廓独立通过双眼和姿态验证时，才允许改选。冻结与导出的点云沿用直接测量像素。导出审计从随包 Q6 与置信度重算条带统计，较早的会话继续按原算法标识检验。详见[可见面复核](reports/geometry/V9_FOREGROUND.md)。

### 点云分层后的联调记录

- [66 项离线回归](../verification/board_test_kit/results_v9/host_20261220_231453_831445/result.json)覆盖协议、接收、几何、帧和测量绑定、定位、点云显示、复核、固件候选算术及现有采集工具入口。运行时的[文件散列](../verification/board_test_kit/results_v9/host_20261220_231453_831445/sources.json)单独保存。
- [Windows UDP 软件回环](../verification/board_test_kit/results_v9/osc9_software_only_20261220_232415_297643.json)收到 481,600 个包，301 个帧号连续，提交离屏绘制 301 次。复用单张 RTL 光栅，时标及帧号在回放中生成。没有真实网口、摄像头、显示器、物理时延或测量成绩。独立核对会话的指令为 `python -s -B -X utf8 software/host_pc/contest_audit_v9.py .sim_out/v9/osc9_software_only_20261220_232415_297643`。


### 冻结点云上的两点量距

[离线样例](../verification/board_test_kit/results_v9/TRAIN_011_span.png)使用开发输入经过整机 RTL 的原始 Q6 栅格，仅在内存中分配测试标定。图中的 119.91 mm 是两个手选支撑点的欧氏距离，不能作为箱子的真实边长或者硬件精度成绩。已通过[端点与会话检查](../verification/v9_verify/test_visible_span.py)。

1. 主界面显示本帧的目标框后按 **U**，在冻结的原前景点层按 **Y**。H、N、O 辅助层需切回原始点层。未标定、无当前帧、未确认前景或解算器切层期间不接受测量。
2. 用右键在点云上依次点击 A、B。左键拖动仍可旋转，滚轮可缩放。只选屏幕上最近、实际可见、相距光标最多 4 个显示像素的点。点的位置以显示的左图坐标为准。可见点由原始 Q6 与置信标志复原。空白区和信息面板无法生成端点。
3. 查看左图坐标、Q6 码、B 减 A 的 XYZ 分量及空间直线距离。两个码各独立尝试 −1、0、+1，共九种组合，显示相对原值的最大距离变化。若越过有效码域则不报变化。它只描述对量化码变化的敏感性，实际测量仍受标定、相机同步、匹配偏差和选点影响。
4. 再点一次选择新的 A，**Y** 退出。切换点层、关闭点云、按 R、断流或换帧时清空端点。**V** 保存这次冻结的原始前景与帧。手动距离在 actions.jsonl 中单独记为 visible_span，不计入自动测量或体积。
5. 关闭工作站后运行上面的 contest_audit_v9.py。报告中的 manual_spans 为完成的手动距离数。只有同时用 V 保存过原始前景，才可逐点复查原始码、置信度与像素是否属于该前景，计入 spans_checked_against_pixels。未保存帧时只能复核记录内的标定计算、帧绑定和数值一致性。


### 两点量距集成后的整机复核

2026-12-21 完成[78 项离线回归](../verification/board_test_kit/results_v9/host_20261221_004124_615529/result.json)，[执行时文件摘要](../verification/board_test_kit/results_v9/host_20261221_004124_615529/sources.json)随结果归档。新增检查覆盖共视层、面积定位、保存与二次重算、两点量距、八帧融合、取景密度及整面视差复核。每项都要求程序退出正常，包含通过标记且无异常堆栈。未连接相机或读取留出样本。

[两点量距版本的软件回环](../verification/board_test_kit/results_v9/osc9_software_only_20261221_005252_167629.json)收到 481,600 个报文，提交 301 帧，帧号连续且 CRC 相符。独立会话复核返回 transport=true、issues=[]。这次从同一幅 RTL 光栅构造了帧号和时间戳，无标定号，无实体目标或屏幕刷新率结论。

~~~powershell
python -s -B -X utf8 software/host_pc/contest_audit_v9.py .sim_out/v9/osc9_software_only_20261221_005252_167629
python -s -B -X utf8 verification/v9_verify/test_visible_span.py
~~~

### 串口入口与排障回归

[80 项回归](../verification/board_test_kit/results_v9/host_20261221_021312_737361/result.json)全部通过，[444 项源文件及固定输入摘要](../verification/board_test_kit/results_v9/host_20261221_021312_737361/sources.json)与 80 个独立日志逐一复核一致。新增检查覆盖 [A5 39 报告和无图像库启动](../verification/board_test_kit/results_v9/host_20261221_021312_737361/status_osc9.log)及[控制与串口原始记录复核](../verification/board_test_kit/results_v9/host_20261221_021312_737361/board_integration.log)。测试期间没有打开 COM9。

串口传输封装现在位于 `software/host_pc/serial_win32.py`。同步固件的命令行可在禁用用户包的 Python 环境启动。旧图像接收程序与延迟回执复用该封装，部署时应一并保留。VTS 控制器测试使用 `test_vts_precision.py`，几何尺寸精度预算使用 `test_precision.py`，避免同名覆盖。

[串口修订后的接收回归](../verification/board_test_kit/results_v9/osc9_software_only_20261221_024109_523286.json)复核了 20 份输入及结果摘要。Windows 本机在约 10.03 秒发完 481,600 个报文。301 帧全部重组并提交离屏绘制。帧号和时间戳由程序生成，图像来自同一幅 RTL 光栅。独立复核命令为 `python -s -B -X utf8 software/host_pc/contest_audit_v9.py .sim_out/v9/osc9_software_only_20261221_024109_523286`。此测试没有产生真实尺寸、网卡吞吐或屏幕刷新率成绩。

