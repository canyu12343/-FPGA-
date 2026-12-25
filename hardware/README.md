# 硬件 · 从双目输入到板上输出

[项目首页](../README.md)　·　[验证工具](../verification/README.md)　·　[板卡手册和点位图](../docs/datasheets/)　·　[路径对照](../docs/REPOSITORY_LAYOUT.md)

要接板子，先选 [实板工程](pds_board_vga64/README.md)。要比较不同策略的时序和资源，先读 [PDS 评估工程](pds_championship/README.md)。两条路径使用不同的顶层和约束，写结果时一并给出器件、时钟、种子和功能配置。

| 任务 | 首先查看 | 核对重点 |
|---|---|---|
| 改双目匹配 | [fpga_core](fpga_core/README.md) | 左右有效区、视差范围、亚像素位宽、行延迟、无效像素处理 |
| 跟踪帧号或控制 | [fpga_sys](fpga_sys/README.md) | 准入、排空、帧号、配置生效点和错误状态 |
| 查摄像头、网口、直连显示 | [pds_board_vga64](pds_board_vga64/README.md) | 顶层、传感器模式、时钟域、引脚和对应的电脑接收器 |
| 评估核心时序 | [pds_championship](pds_championship/README.md) | 比较同一配置的原始报告。只验证核心时不能代替实板结论 |
| 查厂家例程 | [vendor](vendor/) | 对照接口和约束。项目使用的配置以对应实板工程为准 |

## 接手时先分清三种用途

- **OSV8 实拍采集** 使用 [同机采集工具](../verification/teammate_field_kit/README.md)。先确认镜头和标定，再采空场与开发组。
- **OSC9 整机测量** 从 [同相机 E97 源码重建](../docs/V11_SAME_CAMERA_BUILD.md) 开始。换电脑需重新绑定接收端，原电脑的网卡配置不能照抄。
- **HDMI 独立演示** 对照 [双目取景](../docs/V16_DIRECT_PANEL.md) 和 [深度输出验证](../docs/V17_DIRECT_DISPLAY.md)。核心频率、实收帧率和 HDMI 扫描刷新率分开记录。

## 提交前

从仓库根目录运行 `.\OmniStereo.cmd check` 核对板级清单和已发布的 E97 输入。修改已冻结的输入后，旧版校验会失败。需独立建立新版本和证据，保留旧版基线。具体的离线组装、RTL 测试和证据入口见[验证说明](../verification/README.md)。
