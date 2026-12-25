# PG200 整机内部时序记录

[外部接口假设和现场约束](V9_BOARD_IO_REVIEW.md)必须一并阅读。

## 原协商逻辑

以下均为恒等映射的整机工程。五列 setup 按 clk_27m、cam1_pclk、cam2_pclk、pix74、mac125 排列，单位为 ns。Hold 和 MPW 取所有时钟、两个角中的最小值。每个种子核对 30 组时序检查。所有行 LUTM 为 0。

|种子与原始摘要|物理 LUT|FF|DRM Grid|APM|27 MHz|左 PCLK|右 PCLK|74.25 MHz|125 MHz|Hold|MPW|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|[1](../verification/board_test_kit/results_v9/route_live_pds_20261220_175229_934.json)|86402|76362|290|429|14.813|13.104|13.440|2.287|1.766|0.044|3.039|
|[2](../verification/board_test_kit/results_v9/route_live_pds_20261220_182958_605.json)|86431|76362|290|429|12.237|13.231|12.610|1.924|1.558|0.046|3.039|
|[3](../verification/board_test_kit/results_v9/route_live_pds_20261220_183001_728.json)|86005|76362|292|429|14.266|13.850|13.647|1.599|0.792|0.037|3.039|

[三种子 I/O 核对](../verification/board_test_kit/results_v9/pins_all_live.json)的条件结果以 ps 表示。

- DVP 至少需要建立 3274 和保持 3156。
- HDMI 若按上升沿采样，可用时间分别为 3127 和 5772。
- RGMII 可接受采样偏移位于 (1608, 2413)。在恰好 2,000 ps 的假设下，两侧剩余 392 和 413。当前没有扣板级损耗与接收端要求。
- 共 52 个工件与首个内部通过的整机版本相符。构建脚本、清单、绝对路径头文件及单独比较的 PHY 源码不计入此数。原始数据和位流哈希保存在[此组凭据](../verification/board_test_kit/results_v9/board_live.json)。
