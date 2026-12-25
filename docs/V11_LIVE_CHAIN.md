# PG200 现场工作站与整机验证

方向一以双 OV5640 实物输入为准。验收项目见[组委会题目](https://univ.ciciec.com/ziguang-tongchuang.html)。前一阶段的开发集差异、分母和统计约定见[算法选型记录](reports/measurement/V11_CONTEST_ACCURACY.md)。此处将运行证据分为综合与布局布线、传输与协议、几何输出、实物误差四项。任一项通过都不能替代其他项。

## 使用工作站

在已完成本机接收验证的开发机上，保持板卡供电，关闭占用 UDP 52010 的其他接收端，双击 [OmniStereo.cmd metric](../software/launchers/Open_Metric_Station.cmd)。浏览器地址是 `http://127.0.0.1:18613/`。同一台机器有第二个屏幕时，点击“点云副屏”，把新窗口移到副屏。此方式由 PC 显示，独立于板载 HDMI。Ctrl+C 结束工作站。SRAM 断电后须重新下载，旧的 E89 无标定图不能用于该入口。

- 左栏显示原图和校正图。同一亮度曲线可用于左右眼预览，不参与匹配或几何拟合。
- 1 到 4 切换深度、视差、左校正图和点云。深度为按毫米着色的可信像素，视差模式保留低置信编码。点击左校正坐标下任意像素，锁定同一帧的 Q6、置信标志和三维点。无有效视差时不插值。空格恢复实时流。
- 点云可拖动旋转、滚轮缩放、按住 Shift 拖动平移。点云采样自真实左校正坐标，默认每隔 3 个像素取样，最远显示 4.5 m。分辨率、帧率和时延统计按各自数据源计。
- 片上候选是硬件区域的定位结果。可见面位置取自可信视差，箱体中心由刚体模型计算。它们有不同几何定义，都会显示来源帧号。读取模型时切回求解原帧，禁止把旧框画在新图上。
- 片上定位时延是采集时间戳到 CCL 完成，若无候选仍有完成时间。预警时延从首个深度到提交。主机定位用末包到达至主机出数时间，不含采集、硬件流水和以太网前段传输。不得直接将二者称为采集到主机显示的总时延。
- 最近可信像素按光轴 Z 取最小值。预警按每区 24 个可信点计数，单个孤立高视差点不一定触发红灯。五个区域按校正左图从左至右。画面定格时，界面预警也随之定格，板上逻辑独立运行。
- 深度原点采用校正左相机。Z 沿光轴，X 向右，Y 向下。点的深度为 `fx × B / (Q6/64 − d_cx)`。箱体距离按双目中点到拟合中心的欧氏距离。未知尺寸的盒子仅能报告当前估计、输出率和重复性，不能计算准确度。

## 物理程序与防串帧检查

现场入口只读本机校验凭证。不会因接收失败调用软件立体匹配、离线录像或合成相机。测试夹具单独启动在随机本机端口，并显式标识合成输入。原始图像、稠密视差、点云及网卡配置不进 Git。所有标定和程序凭证都保留在本地，受程序哈希、启动表、标定 ID、帧号、相机时间戳和 CRC 共同约束。域名和跨来源请求不接收数据。只使用内存帧，不把相机帧写入工作目录。

E92 的程序依赖本机既有 E89 基准和连续仿真证据。独立检出本仓库不含这些私有产物。更换网卡或镜头相对位置后要重新绑定。队友应继续使用[已发布采集入口](../verification/teammate_field_kit/)，本工具不会改变采集要求。

按顺序运行以下命令。已完成某一阶段时使用原始目录的回执。禁止复用他人网卡的程序。下载命令仅适用于本机直连、单个 PG2L200H 且已核实供电的开发环境，显式指定 -Program 才执行 SRAM 下载。

~~~powershell
# 从仓库根目录运行。手动指定本机的独立端口、已生成的构建目录。
$run = '<optical_日期_时间_微秒_s1>'
$nic = [int](Read-Host '本机直连网卡编号')
$ip = (Get-NetIPAddress -InterfaceIndex $nic -AddressFamily IPv4).IPAddress
$env:PG200_LOCAL_MAC = (Get-NetAdapter -InterfaceIndex $nic).MacAddress
python -s -B -X utf8 verification/v11_verify/optical_gate.py $ip $run --pre
# 以下仅用于首次构建，既有构建不会覆盖
pwsh -NoProfile -File verification/v11_verify/run_optical.ps1 -Run $run
python -s -B -X utf8 verification/v11_verify/optical_gate.py $ip $run --save
pwsh -NoProfile -File verification/v11_verify/load_optical.ps1 -Run $run -Interface $nic -LocalAddress $ip
pwsh -NoProfile -File verification/v11_verify/load_optical.ps1 -Run $run -Interface $nic -LocalAddress $ip -IsolatedCable -Program
# $session 使用下载输出的 wired_ 开头的目录名。独占 COM9 和 UDP 52010。
$session = '<wired_日期_时间_毫秒>'
python -s -B -X utf8 verification/v11_verify/bringup.py $session --seconds 30 --activate
# 后续每次只运行一个接收端
python -s -B -X utf8 verification/v11_verify/field_optics.py --count 15
python -s -B -X utf8 verification/v11_verify/compare_live.py --count 8
python -s -B -X utf8 verification/v11_verify/compare_burst.py --count 6
python -s -B -X utf8 verification/v11_verify/workstation.py --open
~~~

`--activate` 只选择本机物理接收配置，不产生“实物精度已通过”的证书。验证工具独立计算整个光栅的插值和像素数量，交叉校验串口曝光、连通域数、最大面积、前四个区域的原始矩校验值、坐标及五区预警。有效帧一致性、接收是否连续、整机物理精度分别报告。

## 离线防回归

`python -s -B -X utf8 verification/v11_verify/test_station.py` 使用人工平面及长方体，检查错误帧、代次切换、计时回绕、运动拒测、刚体投影及本地网络接口。可选 `--browser` 使用本机 Node、Playwright 和 Edge 校验浏览器交互。命令不访问真实相机。依赖既有开发环境中的原生 Q6 核验库。拉取新副本时按 V10 说明构建本地扩展。

## 板卡实现

本轮目标为 E92 实物 VGA，640 × 480，D96，Q6。物理基线采用本机实测标定的 30.184567 mm，校正焦距 613.25005 px。E89 诊断帧没有标定 ID，工作站不会按毫米解释。实现使用 PDS 2025.2，PG2L200H-6 FBB676，seed 1。五组时钟分别核查快慢角的建立、保持和脉宽。下表给出片内报告，单位 ns。

| 时钟 | 约束 MHz | 最差建立余量 | 最差保持余量 |
|---|---:|---:|---:|
| 系统 | 27 | +11.168 | +0.077 |
| 左 PCLK | 56 | +12.264 | +0.078 |
| 右 PCLK | 56 | +13.135 | +0.170 |
| 视频 | 74.25 | +2.775 | +0.184 |
| MAC | 125 | +1.904 | +0.119 |

综合 LUT 88,443。布线后物理 LUT 97,027，逻辑 LUT 88,396，LUTM 0，FF 91,101，DRM Grid 322/415，APM 431/740。80 个封装引脚和约束一一匹配，双向灰码指针的 24 个同步寄存器已检查 D、Q、时钟和复位。内部 STA 通过，外部接口未签核。报告有 28 个未定时端口，约束文件没有 input/output delay。外部时序需要器件数据手册、实际采样沿和 PCB 延迟依据。不能以单次传输无错代替外部最坏情况余量。多个时钟的 Fmax 不应合并为一个整机频率。

### 校正与计量的区别

冻结的 26 个拟合姿态和 6 个保留姿态互斥。[定点校正核对](../verification/v11_verify/lut_corner_audit.py)从 324 对原始角点逆算固定网格，按 FPGA 的 Q12.4 取整重建整像素采样坐标，再对相邻坐标双线性插值。这里没有重估镜头模型，没有重做棋盘格检测。

| 保留姿态 | 垂直残差绝对值中位数 / px | P95 / px | 最大 / px |
|---|---:|---:|---:|
| 原图 | 2.2180 | 2.7554 | 3.4558 |
| 浮点 OpenCV 投影 | 0.0868 | 0.2770 | 1.0010 |
| 固定网格整像素坐标再插值 | 0.0798 | 0.2661 | 0.9784 |

这组姿态分布以近距和画面上部为主。在固定网格下，横向 8 格和纵向 5 格的角点跨度反算绝对相对误差中位数 0.493%，P95 2.016%。该结果使用确定对应关系的角点和同一标定格距，不能验证未知纸箱的匹配或绝对尺度。

### 算法取舍

[额外对照](../verification/v11_verify/compare_panels.py)尝试先找主平面，再在双目对应边上找侧面后沿。仅采用开发输入，预测和评分在两个进程完成。411 个正例中，360 个不能确认完整轮廓，50 个没有候选平面，仅 1 个输出三维尺寸，最大边误差 15.49%。161 个反例没有输出体积。该路线不进入工作站的尺寸输出，仅供单面可见性诊断。主路径保留全图定位与贴合双目图、可信 Q6 的刚体求解。硬件候选单独显示，避免以中心区域的有无决定整个视野能否测量。

## 本机断电恢复与摆位提示

日常查看只用 [OmniStereo.cmd metric](../software/launchers/Open_Metric_Station.cmd)。SRAM 断电后才需使用 [OmniStereo.cmd restore](../software/launchers/Restore_PG200_SRAM.cmd)。先关闭占用 52010 端口和 COM9 的程序，仅连接这块板的下载器，保持同一双目支架与电脑直连千兆网口。确认提示后按 Y。此操作覆盖易失 SRAM，Flash、网卡、路由和防火墙保持原状。换电脑采集仍按已有的队友任务执行。

[恢复脚本](../verification/v11_verify/restore_station.ps1)只使用当前机器已有的成功会话与本地布线结果。无参数运行下列命令可以先检查，不会发出 JTAG 命令。

~~~powershell
pwsh.exe -NoProfile -File verification/v11_verify/restore_station.ps1
~~~

实际下载还要核验唯一下载器与单片器件、确认 DONE，预留 7 秒相机稳定时间，再做 24 秒双通道实流核验。检查失败时不会调用无标定镜像或自动开启预览。程序指纹与本机证据存在于受忽略的目录，仅凭 Git 检出无法恢复以往的 SRAM。机位或光学组件若变更，要重新核对几何关系。

界面下方新增的摆位检查以所见面中心、法线与两目投影为输入。双目留边指两幅校正图中，投影角点距四边最小距离。沿所见面法线向后假设延伸 10 mm，报告两目中较小的上沿外展像素数。曝光提示对各自校正图的上沿中间六成向内取 11 行，统计灰度不低于 248 的占比，仅在原始帧身份一致时显示。它们用来区分太近、边角出画、顶部视角过小和照明过强。假设的延伸量不进入求解器。

## 深度缺失时停止沿用过去的结果

对仍在计算的慢速箱体解，旧逻辑会比较左右灰度和交集视差。如果当前可信点突然清空，交集不足 64 点就跳过深度比较，灰度不变时，仍可能让此前结果继续出现在信息栏。绘图原本就只在求解原帧绘制八角线框，这个缺陷位于数值结果的有效期判断。

[保留检查](../software/host_pc/geometry_v11/recency.py)现在对照原始包围盒或实测轮廓的投影内部。要求当前与原帧仍有足够多的可信 Q6 重叠，差值小于 1 px 的共同点至少 24 个、占原可信采样点一半以上、覆盖 3 × 3 分区中至少四区。空间分区防止只靠一小块残留纹理继续显示。帧号与时间标识仍指向求解原帧，不会将尺寸换上当前帧号。同一帧直接用原求解结果，未对深度做填充。

开发回放有 VGA 有解初值 354 个与 720p 有解初值 73 个。分别模拟全局置信清零、全局视差清零、仅目标置信清零和仅留 3 × 3 可信块。原判断 1,708 / 1,708 次仍允许沿用，改后 0 / 1,708。未改变的输入保留 427 / 427。右目单独偏移 7 px、全画面移 10 或 50 px 全部停止沿用。横移 3 px 的 VGA 样本还有 22 个通过静止相似性检查。缓存并不提供运动跟踪，不能把历史尺寸记作新一次的测量。显式定格保持原有帧号和提示。

~~~powershell
python -s -B verification/v11_verify/cache_audit.py Refit1 vga
python -s -B verification/v11_verify/cache_audit.py Refit1 rtl
~~~

这两次回放依赖本机 [pose_bank.py](../verification/v11_verify/pose_bank.py) 生成的开发输入，源文件指纹发生变化时要建立新的基准。
