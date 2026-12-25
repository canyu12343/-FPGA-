# PG200 独立 HDMI 直出的 Guard 试验说明

本次目标是保留板上左右取景、校正、视差和 UDP 输出，在板端复现并区分掉锁、画面抖动与单纯的主机收包问题。图像从 FPGA 直接进入 MS7210、HDMI OUT 和副屏。PC 只收数据并按需要发单次诊断命令，画面不经过 PC 合成。

## 验收边界

- 先前的 30 帧 screen 版本在板上显示过画面，随后横向抖动、闪烁并变黑。摄像头有采集、I²C 初始化完成和以太网有帧都不能证明 HDMI 接收端在持续显示。
- 低负载 Lite 双摄直出由现场确认过双目实时跟随。这证明同一条线、转接头和副屏能工作。Lite 与完整版本还存在计算、PLL、引脚驱动策略等多处差异，无法只凭这次对照认定某一项为根因。
- Guard 30 帧继承 screen，42 帧继承 swift。两者只复用摄像头、深度、封包的已验证路径。高速版本继续执行 swift 的 8 个工况检查及第 4 号锁相恢复检查。HDMI、RGMII 引脚复用以及串口仲裁需要新测试。
- 74.25 MHz、1650 × 750 的扫描周期是 60 Hz。60 次刷新可能包含重复图像。用相机帧号、帧间隔、published16、skipped8 和实拍分别评价采集、独立图像交付与副屏稳定性。上板成功必须另有 SRAM 下载回执、实测和目视证据。

## 改动与对照

1. 以厂商 `hardware/vendor/hdmi_out/hdmi_ddr_top.pcf` 为准，RGB24、DE、HS 共 26 个脚改为 8 mA 慢沿，VS 与像素时钟保持 8 mA 快沿。80 个引脚位置、频率与摄像头光学校准不改。厂商 `rtl/HDMI_IN_DDR3_HDMI_OUT_top.v` 使用 148.5 MHz 直通时钟和同沿寄存输出，`rtl/sync_vg.v` 与当前 720p 输出都使用正极性 DE、HS、VS。
2. 像素时钟始终由同一个 SAME_EDGE ODDR 输出。相位 0 在转发时钟下降沿更新 RGB 和同步信号，保留此前模式。相位 1 在上升沿更新，仿照厂商时钟与数据关系。仅当 VS 内连续两个采样都是全黑且 DE、HS 为零才切换。rtr 中 C2O 的半周期余量只对另一沿采样成立，PCB 偏斜、接收器窗口和实际采样沿未知。
3. 默认 RGB888。可将每色仅保留高 4 位或高 2 位，其余置零，RGB24 总线位宽、色彩格式和 FPGA 输出的 Q6 数据均不变。这两档只验证同时翻转噪声，不能据此宣布功耗已下降或算法发生变化。
4. G25 在板上同时复位 HDMI 发射、接收及 PHY0。27 MHz 域等待 1,350,000 个周期后寄存释放并保持，除系统复位不再拉低。失败重试只在 B2 上重放已验证的脚本，最多追加 3 次。运行中重启等下一次状态轮询 STOP，重复命令票据及两秒内重试均受限。0x0502 原样报告，不能据未知位解释 HPD 或 AVMUTE，也不写未核实的寄存器。
5. RGMII 末端旁路观察 1494 字节、OSC9、1599/1600、末包标记。完整末包发送结束才允许静默或恢复。静默期间 TXC 持续、TXD/TXCTL 不翻转，不碰 PHY 复位、MAC 和相机流水。若没有完整末包，动作可能等不到生效。静默不等于板内网络时钟停止，也不能据此单独证明信号串扰或电源问题。

## 离线复核

以下命令在 D:\FPGA 下使用。组装前选择已经过对应门禁的 screen 或 swift 父版本。每个新试验使用新目录，不改历史证据。局域网、本机 MAC 和位流仅保留在本地。

```powershell
$runner='verification/v11_verify/hdmi_guard_route.ps1'
pwsh -NoProfile -NonInteractive -File $runner -Action Stage -Run $parent -Interface 16 -Seed 1
# 将 $run 设为上一步 READY 给出的唯一编号
$env:PG200_LOCAL_IP=(Get-NetIPAddress -InterfaceIndex 16 -AddressFamily IPv4).IPAddress
$env:PG200_LOCAL_MAC=(Get-NetAdapter -InterfaceIndex 16).MacAddress
$env:IVERILOG='D:/cerc01/oss-cad-suite/bin/iverilog.exe'
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
$gate="verification/v11_verify/$($run.Split('_')[0])_gate.py"
python -s -B -X utf8 $gate $env:PG200_LOCAL_IP $run --pre
python -s -B -X utf8 verification/v11_verify/hdmi_guard_test.py $run --full-scan
python -s -B -X utf8 verification/v11_verify/hdmi_guard_link.py $run
python -s -B -X utf8 verification/v11_verify/hdmi_guard_raster.py $run
python -s -B -X utf8 verification/v11_verify/hdmi_uart_win_test.py -v
```

逐条检查退出码。快速预检有四组新增测试，分别覆盖 27 路显示 ODDR、输出静默切换、B2 故障与恢复、UART 完整命令。完整扫描额外验证掩码切换、故意插入 DE 缺口与恢复。链接测试以临时测试台复用实际顶层 G25、RGMII、串口连接及真实 MAC，显示测试以解析图案驱动实际面板 RAM、角标和两套输出单元模型。所有仿真均不接触摄像头、网络传输与串口。

## 布线和上板顺序

仅由当次负责工程的操作者执行。一次只运行一个 PDS，不要跳过任何一项检查。

```powershell
pwsh -NoProfile -NonInteractive -File $runner -Action Route -Run $run -Interface 16
# PDS 退出码必须为 0，status.log 必须含 DONE 与对应编号
python -s -B -X utf8 $gate $env:PG200_LOCAL_IP $run --save
```

五时钟 30 类时序、24 个 Gray 同步寄存器、80 个引脚映射、27 位数据与时钟 ODDR、资源和所有板级约束必须逐一通过。发现综合网表优化重命名时先核对原始 VM 逐引脚对应关系，禁止用忽略错误的方式绕过检查。未通过时保留当前可运行版本。仅在确认复核通过、已获授权、停止冲突的 UDP 接收端并释放 COM9 后，由 `verification/v11_verify/load_scene.ps1` 执行原有的 --program-check、扫描与 SRAM 加载。不得写 Flash。SRAM 回执必须为匹配版本的 DONE=1。上板后先检查默认实时画面，停止专用诊断时再用 bringup.py 独占串口，检查图像与状态对应。

## 诊断命令

默认仅显示指令编码，不打开设备。只有确认当前运行的 guard 编号及对应 `wired_...` 回执、COM9 无其他使用者且需做现场对照时，才在一条命令末尾加 `--write-com9`。status 也需发包。严禁对旧版或 Lite 发这组命令。

```powershell
$cmd='verification/v11_verify/hdmi_guard_port.py'
python -s -B -X utf8 $cmd $wired status
python -s -B -X utf8 $cmd $wired set --phase 0 --rgb 444 --rgmii send
python -s -B -X utf8 $cmd $wired set --phase 0 --rgb 888 --rgmii quiet
python -s -B -X utf8 $cmd $wired set --phase 1 --rgb 888 --rgmii send
python -s -B -X utf8 $cmd $wired retry
python -s -B -X utf8 $cmd $wired set --phase 0 --rgb 888 --rgmii send
```

每次只改变一个变量，测试后先恢复默认。若默认稳定无需切换。建议先观察至少 60 秒，记录黑屏次数、抖动、时钟/灯变化，再确认移动物体两边都跟随。若异常，按屏幕表现分别测试减小翻转、静默、切换相位，恢复默认后再复现。只在必要时单独试重放 B2 初始化。静默期间主机失去 UDP 属于预期，恢复 send 并核对 applied 后再做网络联测。

## 串口契约

- 保留 A539、A53B、A54D 及 A54E 区域记录。没有完整命令就不会新增串口输出。使用 COM9、921600、8N2，设备身份需符合 VID 10C4 / PID EA60。Lite 独立入口可复用 hdmi_uart_win.open_port(115200)，其上层协议不同。
- 请求 16 字节。A5 5E，六个 ASCII 字节 PG200G，op，op 逐位反码，nonce 小端两字节，8B 3C，CRC16 小端两字节。CRC-CCITT 初值 FFFF 多项式 1021，不反射。误码、缺字节、未知命令、超过 3 ms 的请求、停止位错误均无动作。
- op=00 读取，40 触发本地 B2 重试。20 起的设定命令使用 bit3 表示相位，bit2:1 为 0/1/2 对应每色 8/4/2 位，bit0 为静默。回包 24 字节以 A5 5F 开始，核对 op、nonce 和 CRC。对设置命令须确认 controls 递增，之后核对 desired == applied、last_scan_phase、scan_recent。超时不自动重发。
- readback 的 scans16 统计 720p 扫描，both_lit16 统计同步合格且左右有效窗口内均出现非黑像素的扫描，scan_errors_sat8 为饱和计数。published16 与 skipped8 对应图像提交端，分别按 16 位与 8 位处理绕回。它们不能从外部确认 MS7210 的接收状态或副屏是否亮屏。
