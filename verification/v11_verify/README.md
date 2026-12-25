# 工作站与板级验证入口

[文档导航](../../docs/README.md) · [PC 源码地图](../../software/host_pc/README.md) · [板级工程](../../hardware/pds_board_vga64/README.md)

这里的目录名保留了最初的开发阶段。后续版本也会复用本目录。以下按任务选择文件，避免把全部脚本作为一个测试套件连续执行。

## 先选输入

| 目的 | 读哪个入口 | 数据及限制 |
|---|---|---|
| 分析静态识别、移箱和撤销 | [自动状态测试](test_automatic.py) · [运动测试](test_scoped_motion.py) · [地面采样](test_lattice.py) | 使用解析或构造输入，仍要满足本机 Python、OpenCV 或原生库依赖。通过只说明对应夹具有效 |
| 复核真实开发回放 | [已核验记录](studio_archive.py) · [批处理测试](test_studio_batch.py) · [展示测试](test_showcase.cjs) | 需要本机开发数据。浏览器测试另需本地服务和相应依赖。见 [V18](../../docs/V18_STATION_REVIEW.md) |
| 看实时工作站 | [contest_studio.py](contest_studio.py) · [现场绑定](live_binding.py) | 现场模式需真机。`--review` 单独使用开发回放。根目录 `OmniStereo.cmd` 提供 `live` 和 `review` 两个入口 |
| 比较接收器 | [输入一致性](test_cloud_readers.py) · [持续接收](test_cloud_endurance.py) · [点云解码](test_xyz_receiver.py) | 合成包可以检查解码，但部分用例还依赖本机已核验配置，线缆丢包要另测 |
| 排查现场组记录 | [写入](field_intake.py) · [回执](field_receipts.py) · [机位核对](field_registration.py) | 按[现场记录](../../docs/V11_ISSUE1_CAPTURE.md)分组，核验回执不等于通过精度验收 |
| 比较三维算法 | [当前模型评分](joint_score.py) · [工作台对照](bench_room.py) · [输入核验](room_verify.py) | 先核对输入来源和分母。开发回放、解析场景与硬件仿真分开记录 |

## 看硬件时

1. [E97](portable_e97.py) → [E98](portable_e98.py) → [E99](portable_e99.py) 是不同配置的组装入口。请先读[同机重建手册](../../docs/V11_SAME_CAMERA_BUILD.md)和工程清单。
2. [干净副本检查](verify_source_checkout.py)从 Git 索引选取输入。[引脚激励](portable_pins.py)用于确认坏行和正常输入的行为。[重建检查](rebuild_gate.py)核对时序等条件。
3. 显示故障先看 [HDMI 诊断记录](hdmi_guard_notes.md)和 [图像扫描验证](hdmi_panel_scan.py)。示波、目视、主机遥测、数字扫描各自记录。
4. 现场接板前核对输出目录、固件来源和物理连线。下载 SRAM、改网卡、绑定端口和采图都是单独操作。

## 新增用例时

在说明中列出输入、命令、预期结果、反例和可能的外部副作用。若缺标定、镜像或数据，把对应项标成未测。提交代码与脱敏汇总，日志和本地数据留在原保存位置。
