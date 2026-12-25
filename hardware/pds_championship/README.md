# PDS 内核与历史板级配置

[工程首页](../../README.md) · [实板工程选择](../pds_board_vga64/README.md) · [历史报告](../../docs/reports/README.md#早期方案与交接)

这里保留 PDS 2025.2 的多代综合评估入口。先核实顶层、器件、时钟、分辨率、视差数、定点格式和功能开关。某一次内核通过时序，不能据此说明当前整机已通过传感器、网口和 HDMI 的板外时序。

| 入口 | 用途 |
|---|---|
| [build_championship.tcl](build_championship.tcl) · [最初的评估壳](championship_synth_wrap.v) | 回看基础收敛方法 |
| [build_v5.tcl](build_v5.tcl) · [V5 顶层](championship_v5_wrap.v) | 复现 V5 配置与资源记录 |
| [build_v6.tcl](build_v6.tcl) · [V6 顶层](championship_v6_wrap.v) | 复现实验中的吞吐与时序对照 |
| [build_v7.tcl](build_v7.tcl) | 通过 `V7_MODE` 选择 `720p96_ii2_v7`、`720p96_ii1_v7` 或 `720p96_board_v7` |
| [同机 E97 重建](../../docs/V11_SAME_CAMERA_BUILD.md) | 另走按同一组镜头和接收端生成的实板工程 |

## 提交一次时序结果时

1. 记录源码提交、脚本、模式、种子和时钟目标。为新结果选择独立运行目录。V7 提供 `V7_OUT_ROOT` 和 `V7_TAG`。
2. 分开列出综合报告、布局布线资源、多角时序。说明 Setup、Hold、MPW、未覆盖的接口和例外约束。保留失败种子。
3. 说明每帧周期数、实际接纳像素、丢帧、物理显示或接收时长。若只做了 PDS，帧率就写待实测。

[旧版参数页](https://github.com/canyu12343/-FPGA-/blob/7d9b16c00a8dbfee97e90752f4032f9f61e84334/pds_championship/README.md)保留早期实验背景。其根目录脚本与历史运行路径可能已经归档。
