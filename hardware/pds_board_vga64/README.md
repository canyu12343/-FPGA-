# PG200 实板工程

[工程首页](../../README.md) · [E97 重建](../../docs/V11_SAME_CAMERA_BUILD.md) · [副屏实测](../../docs/V16_DIRECT_PANEL.md) · [整机验收状态](../../docs/V18_STATION_REVIEW.md)

## 根据输出选择固件

| 目标 | 数据通路 | 工程依据 |
|---|---|---|
| 换电脑采集原始双目 | OSV8，UDP 52008 | 按 [01 至 05 采集步骤](../../verification/teammate_field_kit/README.md)操作。先确认同一套镜头与固定支架 |
| 复现 VGA 深度调试 | OSV9，UDP 52009 | [V9 深度工程](depth_v9/) · [历史接收说明](../../docs/V9_DEPTH_PIPELINE.md) |
| 当前整机工作站 | OSC9，UDP 52010 | [E97 基础清单](contest_v11/same_camera/assembly.json) · [E98 生成器](../../verification/v11_verify/portable_e98.py) · [E99 生成器](../../verification/v11_verify/portable_e99.py) |
| 排查 HDMI 链路 | 板端 HDMI OUT 直连副屏 | [图案探针](hdmi_probe_v11/) → [双目灰度](hdmi_live_v15/) → [彩色取景与面板](hdmi_ui_v16/) |
| 调试历史串口链 | COM9 等本机实际端口 | [双摄 UART](live_uart_dual/) · [旧版上板说明](README_BRINGUP.md) |

彩色双目取景曾稳定显示约 42 个新帧/秒。该镜像关闭完整深度与网口输出。需要网口三维测量时要选整机镜像。[V17 深度候选](../../docs/V17_DIRECT_DISPLAY.md)的数字扫描与内部时序已有记录，实体副屏仍需单独验收。

## 修改硬件前先查哪一层

- **时钟和引脚**先读对应工程的生成器及约束。[旧版板级顶层](rtl/)和 [V9 板级结构](contest_v9/)提供历史实现。当前工程还有跨版本的文件及补丁，不能只从目录名确定实际顶层。
- **节拍与传输**从 [发送队列](contest_v10/contest_queue_v10.v)、[节拍控制](contest_v10/slot_pacer_v10.v)、[报文头](contest_v11/osc9_header_v12.v) 和 [XYZ 单元](contest_v11/xyz8_v12.v) 追到生成的顶层与 PC 解码器。
- **显示**对照 [显示桥](contest_v11/display_bridge_v14.v)、[面板实现](hdmi_ui_v16/) 与 [V17 显示单元](hdmi_ui_v16/detail_cell_v17.v)。副屏扫描频率、实际换帧和电脑整帧接收必须独立计数。

## 换电脑时

先确认任务是原图采集还是完整深度测量。前者走同机采集套件，后者按 [E97 重建手册](../../docs/V11_SAME_CAMERA_BUILD.md)核对编译依赖、网卡绑定和光学参数。不要直接复制另一台机器的本地运行目录。SRAM 重新下载会中断当前画面，断电后需要恢复。

提交时记录器件、配置、时钟约束、种子、WNS、TNS、外部接口检查范围及实板现象。核对文件清单后再报告整机成绩。
