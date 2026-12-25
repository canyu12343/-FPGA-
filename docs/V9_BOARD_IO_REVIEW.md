# PG200 整机信号与板级时序核查

当前检查对象为 PG2L200H-6 FBB676、两路 OV5640、MS7210 和 RTL8211F。完整输入为 640×480，UDP 发往 52010。HDMI 按 1280×720p60 扫描片内预览。校准号为零的镜像仅用于诊断。实际连接、PHY 延迟、稳定视频与毫米级准确度均待板测。

## 先排除假千兆

在原版 [MDIO 控制器](../hardware/pds_board_vga64/io_v8/phy_v8.v)上，给出“链路成立、对端具备千兆能力、实际协商到百兆”的回放，发送使能仍为高。约 578 Mb/s 的实验视频流无法通过该链路。原版 live 镜像仅作内部收敛对照，板测前还需要从接收端单独确认实际协商速率。

[修订控制器](../hardware/pds_board_vga64/gbe_v9/phy_v8.v)保留原引脚和数据接口。在 32 个 MDIO 地址上找 001C:C916，检查周转位，读回页号、延迟配置和协商状态。对 BMSR、1000BASE-T 状态及 PHY 专用模式做一致性检查。先写选页并读回 0xD08，寄存器 0x11 保留无关位，只置 bit 8。再查 0xA43 页的 0x1A，要求协商完成、1 Gb/s、全双工、链路有效且无 Jabber 告警。恢复标准页并连续两轮合格才放行。电缆拔出、协商退回低速、无响应及错页均撤销使能。严禁重复加入第二个 2 ns 时钟延迟。寄存器依据为 [RTL8211F-CG Rev. 1.7 §8.3.18](https://xonstorage.z8.web.core.windows.net/pdf/realtek_rtl8211ficg_apr22_xonlink.pdf#page=53) 和 [Linux 主线 Realtek PHY 驱动](https://github.com/torvalds/linux/blob/master/drivers/net/phy/realtek/realtek_main.c)。

[独立 MDIO 波形回放记录](../verification/board_test_kit/results_v9/phy_test_20261220_200925_670155.json)包含原版的反例、短周期故障注入与生产轮询间隔检查。故障注入模拟地址 21，包含 83 次模式查询、1,140 次读、390 次写和 9 次延迟修正。默认间隔 135,000 个 27 MHz 周期，一次退速测试在 158,660 周期即约 5.876 ms 后撤销。该时间没有包含现场 PHY 的状态更新延迟，也不能充当所有相位下的最坏界。

## 管脚与边沿

[板卡手册](datasheets/MES2L676-200HP硬件使用手册_v1.2.pdf)物理页 29、30、38 至 40 对应 [管脚核对脚本](../verification/v9_verify/io_contract.py)中的 39 个网络。整机报告还有独立的 80 脚绑定检查。

- TXC 为 G16、TXCTL 为 D20，TXD[3:0] 为 D21、C21、B21、E20。时钟上升沿送低四位、下降沿送高四位，两个边沿均传发送使能。
- MDC 为 A25，MDIO 为 E21，共享复位 RSTN_OUT 为 G25。HDMI 发送芯片与 PHY 不可互相独立地随意拉低这根复位。MS7210 使用写地址 0xB2，SCL、SDA 为 K22 和 K23。
- 视频时钟为 T24，HS、VS、DE 分别为 R20、R21、N19。RGB888 和控制信号在像素时钟上升沿更新，输出转发时钟反相。下表只讨论外设按转发时钟上升沿锁存的假设。
- 两路 DVP 用各自 PCLK 的上升沿锁存数据，包络同时覆盖 D[7:0]、HREF 和 VSYNC。正式核验必须使用相机在当前寄存器配置下的实际输出关系。

### 本轮布线警告复查

默认管脚属性表（本机 `.sim_out/v9/gbe_pds_20261220_201058_828/prj_tasks/pnr_1/place_route/ports_defalut_attribute.txt`）列出 80 个端口。新网口逻辑的三次布局与旧版参考布局均得到同一个文件摘要 `ca40ad0e4007d8bd5fc8fa5c88785dee8fe27f3342a1c9f66f6fe7bc963f8cf7`。每次日志各有 42 条 ConstraintEditor-4040 提示，按管脚去重为 21 个复用位置，均为 HDMI 相关信号与共用复位 G25。三次布局的管脚集合与旧版一致。

相机和 MS7210 控制线在表中均显示 OPEN_DRAIN 为 OFF。[相机主机](../hardware/pds_board_vga64/live_uart_dual/rtl/i2c_master.v)和 [MS7210 初始化](../hardware/pds_board_vga64/io_v8/ms7210_v8.v)使用三态输出，只在需要时驱动低电平。应实测上拉电压、释放后的上升沿与应答。MDIO 用独立的读写换向逻辑，核对时要看 MDC 及第二个换向位。不能把控制线统一套用相同驱动配置。

## 内部时序和外部时序各自需要什么证据

`report_station_pds.py`读取原始综合、布线、多角时序和位流文件。各时钟的 Slow 与 Fast 均检查 setup、hold、minimum pulse width 的最小裕量、总负裕量和违例数。路由估算、单角 Fmax 以及三个种子的平均数都不能替代它。

`check_pin_times.py`读取同一次 PDS 的 Input Ports Setup/Hold 和 Output Ports Clock-to-out 表。`io_contract.py`对相同源文件、不重复的种子取最坏值，重新计算报表和摘要并核对引脚。没有虚构输入输出延迟或把接口一律设为异步。当前约束里两类 I/O delay 均为 0 条。报告列有 28 个未按外部到达时间约束的端口。内部零违例仍需补外部约束与实测。

这 28 条 Timing-4086 包括两路 DVP 各 10 条，以及 hd_scl、hd_sda、i2c_sda[1]、i2c_sda[2]、key、mdio、rstn 和 uart_rx。后八条需要按各自采样、换向或异步输入关系核查。RGMII 和 HDMI 的输出也缺接收端约束，不能用这 28 条输入提示推算输出完整性。

1. DVP 表列出在 FPGA 封装处，数据在有效采样沿之前、之后至少需稳定多久。现场的最坏可用时间应分别扣除这些值。不得把 Sensor 的 typ 延迟直接当作 PVT 上界。
2. HDMI 在 50% 占空比、无 PCB 走线偏差与抖动、接收端上升沿采样的前提下列出可用建立与保持时间。还须扣除 MS7210 的要求及板级损耗。
3. RGMII 从 125 MHz 半周期 4 ns 出发，用所有数据、控制和转发时钟的独立早晚极值算出采样偏移开区间。独立取极值会丢失 PLL 公共路径相关性。偏移恰为 2 ns 的两侧余额还要扣除收端要求和抖动等，既不能直接判通过，也不能据此认定实板必然失败。
4. [Realtek 时序表 60](https://xonstorage.z8.web.core.windows.net/pdf/realtek_rtl8211ficg_apr22_xonlink.pdf#page=67)区分不集成延迟和由发送端集成延迟的接口。无集成延迟的源端 skew 规格 ±0.5 ns 与带发送端延迟时接收端 1 ns 的建立、保持规格对应不同拓扑。目前预期是 MAC 同沿输出加 PHY 内部延迟。先核准芯片版本、配置读回、板上走线和测量参考点，再填写实际预算。不能直接把后者套到当前时钟。


### 当前千兆诊断版

[三轮完整报告](V9_BOARD_GBE.md)按同一组 RTL、ROM 和约束核对实际布线及位流。三次都通过了 80 个管脚的对应检查，五个时钟、两个角、建立、保持和脉宽共 90 项检查无违例。最小建立裕量为 +1.328 ns，保持为 +0.047 ns，脉宽为 +3.039 ns。三轮物理 LUT 为 86,061～86,141，FF 为 76,372～76,373，DRM 为 289～290 格，APM 均为 429，LUTM 均为 0。整个测量通路仍以 27 MHz 运行。125 MHz 是以太网发送时钟。

现场首选[种子一的恒等映射诊断包](../verification/board_test_kit/results_v9/firmware/OSC9_identity_7dced430879e.zip)。保留该版是因为已逐项核验完整压缩包和操作入口。种子三的网口片内建立裕量最高，但三轮的 RGMII 引脚包络一致，没有证据表明换种子可改善外部接口。切换位流时，必须一起更换操作页中的工程名并重新核对摘要。

[三轮引脚复核](../verification/board_test_kit/results_v9/pins_all_gbe.json)取最不利的边界。DVP 需要封装处数据在采样前后分别稳定至少 4.076 和 3.236 ns。HDMI 在上文假设下剩余 3.108 和 5.855 ns。RGMII 在采样偏移恰为 2 ns 且不计额外开销时，建立与保持分别只剩 392 和 413 ps。优先核准 PHY 的内部延迟选择、板上偏差与实际收包结果。校准号 0 的镜像没有真实网格，现场标定后必须再验一次选定的物理工程。

[种子一功耗估算](../verification/board_test_kit/results_v9/power_gbe_20261221_021415_151.json)使用已布线数据库的独立副本。已复核器件、原始数据库、五个时钟频率与功耗分项。PDS 给出的片上总估计为 2.71701 W，其中静态 0.805195 W、动态 1.91182 W。AD-Census、SGM 和 ZNCC 三部分的动态估计合计 0.880864 W。模型采用 Typical、环境 25 °C 和默认活动率，未导入真实开关波形，整体置信度为 Low。这个数字只能用来确定后续测量重点，不能作为整板实测、能效成绩或新旧版本节电量。

从工程根目录复核时使用下面的命令。脚本校验原始综合、布局、多角时序、生成位流、管脚表、PHY 波形记录以及对照组，保留外部时序和实测状态为未核验。

~~~powershell
$runs = @('gbe_pds_20261220_201058_828','gbe_pds_20261220_231400_003','gbe_pds_20261220_231413_048')
python -s -B -X utf8 verification/v9_verify/io_contract.py @runs --receipt verification/board_test_kit/results_v9/pins_all_gbe.json
python -s -B -X utf8 verification/v9_verify/board_fits.py --gbe @runs --check
python -s -B -X utf8 verification/v9_verify/report_power.py power_gbe_20261221_021415_151 --check
~~~

### 原整机三种子对照

[原网口版本的五个时钟和三种子实测表](V9_BOARD_LIVE.md)。独立的 90 组时钟检查全部满足约束，三份位流均存在。最小建立裕量为 0.792 ns，最小保持裕量为 0.037 ns。最坏 RGMII 假设余量仅为 392 / 413 ps，必须等板测确认。外部时序状态保留为未核验。

先前的[淘汰布局](../verification/board_test_kit/results_v9/route_live_pds_20261220_165706_324.json)虽然片内时序通过，却使用 44 个 LUTM。归档脚本单独读取当时的原始 .ror、.rtr 和快照，确认该版本不具备交付资格。当前 UART 延迟票据寄存器已替换，三个种子均为 LUTM 0。保留 DRC-2024 的 sda_tri[0] 未用逻辑提示，不能宣称工程完全没有警告。两路相机实际接 [2:1]。对其他警告新增或常量传播需要重新审查。

[第一个种子的功耗工具记录](../verification/board_test_kit/results_v9/power_live_20261220_182950_969.json)采用 Typical、25 °C 和 PDS 默认活动率传播。工具总估计为 2.71937 W，静态 0.805421 W，动态 1.91395 W。模型置信度 Low。未导入切换波形，未计入两台相机、PHY、HDMI 外设和整板电源损耗，不是实测板卡功率。

~~~powershell
Set-Location -LiteralPath D:\FPGA
python -s -B -X utf8 verification/v9_verify/board_fits.py --check
python -s -B -X utf8 verification/v9_verify/test_io_contract.py
~~~

