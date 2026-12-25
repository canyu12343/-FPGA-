# OmniStereo PG200 V8 到货联调手册

适用工程 D:\FPGA，PDS 2025.2，PG2L200H-6 FBB676。开机前先核对板型、双摄排线方向和供电。按板卡手册连接下载器，保留旧 UART 测试工程。脚本仅在明确调用 Load 时下载 SRAM，不写 Flash。

## 先看交付边界

- 文件 board_test_kit/results_v8/STATUS.md 和 board.json 对应指定快照，记录独立深度核、盲测与本次 I/O 镜像三组结果。判定可进入台架要求 eligible 为 true。更换源码、约束、位流或实验目录后须重新核对指纹和证据。
- 本次上板候选为 hardware/pds_board_vga64/io_v8/io_v8.v。两路 OV5640 输出 VGA RGB565，每像素取 (R+2G+B)/4。行长、行数、配对、相位和锁定状态都参与提交。两眼各用双缓冲，每银行 19 片 16K×8，跨时钟握手后读出。无 DDR3，无片上 D96，无板端深度输出。
- HDMI 走 MS7210，输出 1280×720 60 Hz 时序。左右眼各抽样至 160×120，放大四倍并排，上下留黑边。无新画面约 13 个显示帧或按住 C23 时显示彩条。支持单独接屏，拔掉网线不应影响 HDMI。原始分辨率和细节检查用网口。
- 网口走 RTL8211F，MDIO 识别 001C C916 后配置内部 TX 延迟并回读，参考 [Linux Realtek PHY 驱动](https://raw.githubusercontent.com/torvalds/linux/v6.10/drivers/net/phy/realtek.c)。链路位来自 BMSR 和对端千兆全双工通告，现场同时核对电脑端协商结果。不要重复添加 TX 时钟偏移。
- 单向 UDP，仅限隔离直连。源 192.168.77.2，目的 255.255.255.255，两端端口 52008，无 ARP、ping 或重传。IPv4 UDP 校验和为 0，有以太网 FCS。每行一包，网络字节序 OSV8、u32 帧号、u16 行号/480/640/类型，后随 640 对 LR 灰度。类型 1 为真机，2 为测试。每行 6000 个 125 MHz 周期，每对占 23.04 ms。30 对/秒的像素载荷为 147.456 Mbit/s，百兆无法承载。
- 标定、八帧融合、D96 Q6、ZNCC 和点云目前在电脑离线运行。720p D96 独立 FPGA 核的吞吐和时序单独记录，不能与本镜像相加宣称已上板。325 格位的 I/O 和三百余格位的独立深度核无法直接同时装进 415 格位，需要先改成 DDR3 帧缓存与行缓存，验证仲裁及丢帧再合入。

## 第一轮接线与检查

1. 板卡 HDMI **OUT** 接现有 HDMI 线，再接 HDMI 母转 Mini HDMI 公转接头至便携屏。给便携屏 USB-C 独立供电，选择 HDMI 信号源。接头型号以屏幕规格及实物为准，不要强插。
2. Cat6 直连开发板和电脑的千兆以太网口，允许使用千兆扩展坞。避免接入宿舍、路由器或办公网。仅为专用网卡设 192.168.77.1/24，无网关或 DNS，避免其他网卡同网段。只允许测试 Python 进程在该接口接收来自 192.168.77.2 的 UDP 52008。脚本不更改网络或防火墙。HDMI 独测时可不接网线。
3. 在 D:\FPGA 的 PowerShell 7 执行下列检查。Check 只刷新证据并查询本机网卡，无 JTAG、COM、下载或发包。确认物理隔离后再用 Load。单下载器、单 PG2L200H、哈希和离线门禁都要通过，配置后要求 DONE=1。

~~~powershell
pwsh -NoProfile -File verification/v8_verify/bench.ps1 -Mode Check
pwsh -NoProfile -File verification/v8_verify/bench.ps1 -Mode Load -IsolatedCable
~~~

4. 等两眼完成曝光锁定和 VTS 调整。逻辑 LED[7:0] 从高到低为千兆条件、PHY 已识别、HDMI 配置错误、HDMI ACK、预览有效、采集准入、右相机、左相机。电平极性以板上原理图为准。G25 是共享复位，K22/K23 给 HDMI，总线 0 不外接。C22 复位，C23 低有效选择测试。
5. 先按住 C23 至屏幕变彩条，保持按住执行 Pattern 至结束。释放按键等待恢复双目画面，再开两个终端分别执行 Status 和 Live。需关闭其他占用 COM9 的程序。

~~~powershell
pwsh -NoProfile -File verification/v8_verify/bench.ps1 -Mode Pattern -Seconds 12 -Preview
pwsh -NoProfile -File verification/v8_verify/bench.ps1 -Mode Status -Seconds 30
pwsh -NoProfile -File verification/v8_verify/bench.ps1 -Mode Live -Seconds 30 -Preview
~~~

每次执行会输出 board_test_kit/results_v8/bench_时间戳 的实际路径。Pattern 在链路可用时约每秒一对递增斜坡，要求每字节一致。Status 读取 COM9 921600 的 A5 38 开头 20 字节记录，无独立 CRC，仅作诊断。没有配对就没有记录。稳态 30 秒至少 870 包、双目已锁、行差绝对值 ≤2、无序号丢失、stale 与 capture_loss 不增长，且 HDMI 配置正常。现场须另查网卡协商千兆，实际屏幕无撕裂、左右正像无对调，可用单眼遮挡确认。不要将 ACK 当作显示成功。

Live 在 30 秒至少 870 个完整对且 ≥29 对/秒，无坏包、重复、旧包、跳帧或中间缺行，接收窗口起止处的残帧单列。首个连续 8 对原始图在采集结束后写入 pair，link.json 保留验收结果。按 Esc 提前结束、错模式或链路失败都不能进入标定或计量。若开预览失败，保留失败记录并关闭 Preview 复测，区分 GUI 和链路瓶颈。正式验收再做 300 秒稳定性、断线重连、遮挡和三次冷启动，保证断流后画面不伪装成实时。

## VGA 标定与点云

同一固定双目支架、焦距、分辨率和朝向下采至少 20 个不同的合格棋盘格姿态，建议 25–30 个，覆盖四角、不同距离与倾角。每个姿态静止后运行第一条一次。参数中的 18 mm、9×6 仅为示例，须实测格距、核对内角点数。取每次首对图，每五个有效姿态留一组独立验证，要求至少 16 训练、4 留出，基线 28–33 mm，双目标定 RMS 和留出垂直残差 P95 均 ≤0.5 px。旧缩略图标定不可复用。

~~~powershell
pwsh -NoProfile -File verification/v8_verify/bench.ps1 -Mode Live -Seconds 4 -CalibSet desk01
python -s -X utf8 -B software/host_pc/calibrate_v8.py board_test_kit/results_v8/calib_desk01 --square-mm 18 --cols 9 --rows 6 --out board_test_kit/results_v8/desk01.json
~~~

换成静止实物，使用上面的 30 秒 Live 命令另采，以下的 bench_实际时间戳 要替换成这次输出的目录名。输出目录须为新路径。

~~~powershell
python -s -X utf8 -B software/host_pc/measure_burst_v8.py board_test_kit/results_v8/bench_实际时间戳/pair board_test_kit/results_v8/desk01.json board_test_kit/results_v8/box01
~~~

先校正后做运动、曝光和局部变化检查，再对 8 对图逐像素去掉两端各一帧并平均。输出 cpu_q6.npy、cpu_cloud_mm.ply 和 measurement.json。点云单位 mm，保留强度。只有 valid 为真才能展示尺寸。拒测时不得拿历史结果顶替。准确率需用有实测真值的独立箱体在各距离验证，原始通过率、拟合门控通过率和拒测率同时报告。

## 离线证据与限制

- 快照 .sim_out/v8/io_20261219_214859_963。布局布线后 DRM 325/415，APM 0，LUT 3945+752，分布式 RAM 为零。mac125 建立余量 +0.840 ns，Fast 保持 +0.088 ns，pix74 建立 +6.558 ns。仅覆盖已约束路径。DRC-2024 对应未外接的 SCCB 0 内部三态。Timing-4086 及外部输入输出延迟尚未完全覆盖，需实测 DVP、MS7210、MDIO 与 RGMII。旧试验目录不作为可下载版本。
- .sim_out/v8/verify_20261219_214844_439 覆盖 MS7210 的 49 次写入及异常 ACK、PHY 扫描、采集坏行、跨银行、完整 HDMI 一帧、960 个 MAC 包、D96 反馈 6467 次对拍。chain_20261219_215244_717 仿真用理想时钟及 DDR 输出模型，强制 stream_ok 和 link，双目 RGB565 到线上 480 个包、614400 个亮度字节和 FCS 逐一比较。控制面单测，尚无整板物理验证。
- Windows UDP 本机回环 90/90，约 29.99 对/秒。合成测试覆盖 20 姿态标定、错眼、丢帧、运动、已知 20 px 视差和无箱体拒测。均不计入真机数据。独立 720p 核 II=1 每帧 942167 周期，30 帧 CRC 与 V7 一致，零丢帧。纯计算 60 帧需 56.53002 MHz，未计 I/O 及 DDR 竞争。100 MHz 时序按每个种子独立判定。
- verification/v8_verify/report.py 只汇总固定实验目录。run_io.ps1、run_chain.ps1、run_frames.ps1、run_pds.ps1、run_blind.ps1 是重跑入口。重跑会产生独立目录，不能自动覆盖当前候选。0.5/1/2/3 米各 100 场，两组盲测各距离原始和门控通过均需 ≥95，拒测计入分母。
