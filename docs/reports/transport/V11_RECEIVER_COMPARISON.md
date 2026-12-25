# 三种主机收包方式与双窗口实测

**保留原收包器作为默认值。** 新增两种独立实现，在同一块 E95 s1 实板上逐个测试。两种新实现的队列最坏等待时间都缩短了，但未提高整帧到达率。较长的调度停顿仍可能使画面短暂停住。现阶段不建议再以扩大队列为主要优化方向。未更改网卡配置。

## 三组相同的操作

每组约 360 s。640 × 480，双目原图、校正图、FPGA 输出的 D96 Q6 和置信度，测量端执行全像素校正验证、片上候选复核、独立定位和建模。两路本机浏览器同时观察 300 s。布局布线、四路低优先级 Verilator 计算也在运行。对照按 IOCP、大环、原环的顺序，资源负载随 PDS 阶段变化。各模式只跑一个窗口，这个对照不能证明某个实现总能胜过另一种。

| 实现 | 完整帧 / 序号跨度 | 完整接收 Hz | 缺帧 | 驱动丢弃增量 | 环峰值 / 容量 | 应用取包最大落后 ms | 主页面 / 点云更新 Hz | 最长页面间隔 ms |
|---|---:|---:|---:|---:|---|---:|---|---:|
| 原环 direct | 10807 / 10812 | 30.0025 | 5 | 1841 | 4066 / 8192 | 83.76 | 27.81 / 28.63 | 201.2 / 185.1 |
| 大环 wide | 10802 / 10814 | 29.9831 | 12 | 5944 | 2082 / 16384 | 42.47 | 27.99 / 28.59 | 394.5 / 403.8 |
| 预投递 iocp | 10801 / 10813 | 29.9831 | 12 | 8538 | 1985 / 16384 | 40.66 | 27.98 / 28.71 | 258.9 / 264.2 |

- 双目传感器时间戳均为 30.0161 Hz。缺帧按首末完整帧之间的实际序号统计。启动时碰到一张尾帧会计入协议计数，不会混入上表。29 次缺帧均伴有邻近驱动丢弃计数变化。网卡错误增量为零。
- 三路无缓冲溢出、无套接字重开、无共享槽遗漏、无过期帧递交和浏览器标注错配。此前不同场次有溢出，仍保留[过载恢复与失败记录](V11_INPUT_RECOVERY.md)。浏览器的更新率为读到不同帧号的频率，无法由此推断显示器刷新率。
- 原环、大环、预投递分别完成 10799、10794、10793 次定位复核，其中 10490、10541、10506 次有受支持的可见面。当前约 0.35 m 的摆位无法证明完整箱体尺寸。快速定位不能计作三边测量。上述等待时间从软件接收器取到包起算，不包含包还在网卡或操作系统内等待的时间。
- 仅加大容量的版本在隔离目录内编译，原版代码仅替换环容量常量。IOCP 同时保有 256 个独立的接收请求。完成顺序可能变化，先按投递顺序提交每个原始数据包，再走共同的校验器。停止时要等所有未完成的请求结束以后才释放用户空间缓冲。[Winsock 接收顺序](https://learn.microsoft.com/en-us/windows/win32/winsock/overlapped-i-o-2)、[完成队列](https://learn.microsoft.com/en-us/windows/win32/api/ioapiset/nf-ioapiset-getqueuedcompletionstatusex)、[取消未完成请求](https://learn.microsoft.com/en-us/windows/win32/api/ioapiset/nf-ioapiset-cancelioex)

## 验证入口

[本机回环](../../../verification/v11_verify/test_udp_queue.py)三种方式各检查 32842 个数据包，以及 8 次空队列关闭。包括小包、跨环、错误端口和过大报文，截断包不得成为合法包。另一个[强制过载测试](../../../verification/v11_verify/test_queued_restart.py)在两种新队列上都观测到 16384 槽满和一次恢复。恢复前后帧号与 CRC 正确，故障帧未提交。原环的 8192 槽测试也通过。生产入口没有合成数据注入选项。

~~~powershell
python -s -B -X utf8 verification/v11_verify/build_receiver.py
python -s -B -X utf8 verification/v11_verify/test_udp_queue.py
python -s -B -X utf8 verification/v11_verify/test_queued_restart.py iocp
python -s -B -X utf8 verification/v11_verify/test_queued_restart.py wide
# 已接入同一工作站时，按次指定 direct、wide 或 iocp。一次只运行一个接收端。
python -s -B -X utf8 verification/v11_verify/test_live_pipeline.py --interface $DedicatedIfIndex --seconds 360 --isolate-input --reader iocp
# 工作站开始后可从另一终端用本地 Playwright + Edge 核对两个页面。
node verification/v11_verify/check_live_windows.cjs 300
~~~

本机数值记录依次为 `station_20261222_091619_347719`、`station_20261222_092233_506887` 和 `station_20261222_092850_858374`。网口报告中的 `station` 与 `source` 分别校验同目录汇总和计数器文件。没有保存真板图像或点云。
