# PC 工作站与几何测量

[工程首页](../../README.md) · [操作手册](../../docs/V11_CONTEST_STUDIO.md) · [实物结果](../../docs/V18_STATION_REVIEW.md)

## 选对入口

| 要做的事 | 从仓库根目录运行 | 要求 |
|---|---|---|
| 查看真实在线数据 | [OmniStereo.cmd live](../launchers/Open_Contest_Studio.cmd) | 本机已经完成标定与固件绑定，匹配的板端程序正在发送 OSC9，UDP 52010 可用。网页默认端口 18615 |
| 回放走廊实拍 | [OmniStereo.cmd review](../launchers/Open_Corridor_Review.cmd) | 本机保留相应 E97 开发数据及校验记录。仅回放，默认端口 18616，不占用采集 UDP |
| 复现上一代工位 | [OmniStereo.cmd metric](../launchers/Open_Metric_Station.cmd) · [说明](../../docs/V11_LIVE_CHAIN.md) | 旧工作站默认端口 18613，与新工作站避免同时接收一条 OSC9 流 |
| 仅采集给队友 | [teammate_field_kit](../../verification/teammate_field_kit/README.md) | 使用 OSV8 和 UDP 52008，按套件顺序操作 |

网页按钮打开的第二个浏览器窗口由电脑渲染。直接接入 FPGA HDMI OUT 的副屏由板端单独生成。

## 一帧数据经过哪些文件

| 环节 | 文件 | 修改时关注 |
|---|---|---|
| 选择现场或离线模式 | [contest_studio.py](../../verification/v11_verify/contest_studio.py) · [实时绑定](../../verification/v11_verify/live_binding.py) | 接收器模式、标定和版本核验失败原因 |
| UDP 与点云 | [OSC9 报文](udp_contest_v9.py) · [E99 解码](geometry_v11/quality/metric_wire.py) · [点云输入](geometry_v11/quality/cloud_input.py) | 帧头、序号、CRC、完整帧计数与 XYZ 同步 |
| 几何量测 | [measure.py](geometry_v11/measure.py) · [双目光学](geometry_v11/optics/) · [联合拟合](geometry_v11/joint/) | 视差、支持面、轮廓和两眼重投影约束 |
| 自动状态 | [automatic.py](geometry_v11/studio/automatic.py) · [tracking.py](geometry_v11/studio/tracking.py) · [时序](geometry_v11/studio/cadence.py) | 局部运动、过期读数、丢帧和重新测量 |
| 流与页面 | [stream.py](geometry_v11/studio/stream.py) · [server.py](geometry_v11/studio/server.py) · [页面](geometry_v11/studio/index.html) · [三维视图](geometry_v11/studio/space.js) | 显示帧号、量测来源、拒测提示和首次载入 |
| 走廊回放 | [数据核验](../../verification/v11_verify/studio_archive.py) · [批处理](../../verification/v11_verify/studio_batch.py) · [历史页数据](../../verification/v11_verify/studio_history.py) | 保持开发组身份和数据摘要一致，缺少原始资料时停止回放 |

## 提交前如何判断改动是否有效

- **识别**记录有箱时发布完整模型的组数、空地误报、遮挡拒测和拿走物体后旧结果保留时间。
- **精度**按距离分别统计三边、体积、中心距和拒测。显示的可见面中心与箱体中心要区分。
- **性能**分别记录首次有效模型等待、整帧接收、页面呈现和独立重测次数。窗口持续刷新不能证明每次都算出了三边。
- **旧接口**保留 [workstation_3d.py](workstation_3d.py) 和 [早期串口工具说明](https://github.com/canyu12343/-FPGA-/blob/7d9b16c00a8dbfee97e90752f4032f9f61e84334/host_pc/README.md)供版本复现。新增测量功能先查上表的实际调用路径。

回归入口见[验证工具导读](../../verification/v11_verify/README.md)。
