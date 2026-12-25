# PG200 整机内部时序记录

[外部接口假设和现场约束](V9_BOARD_IO_REVIEW.md)必须一并阅读。

## 实际协商千兆全双工才发送

以下均为恒等映射的整机工程。五列 setup 按 clk_27m、cam1_pclk、cam2_pclk、pix74、mac125 排列，单位为 ns。Hold 和 MPW 取所有时钟、两个角中的最小值。每个种子核对 30 组时序检查。所有行 LUTM 为 0。

|种子与原始摘要|物理 LUT|FF|DRM Grid|APM|27 MHz|左 PCLK|右 PCLK|74.25 MHz|125 MHz|Hold|MPW|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|[1](../verification/board_test_kit/results_v9/route_gbe_pds_20261220_201058_828.json)|86141|76372|290|429|12.438|12.251|12.552|2.371|1.352|0.058|3.039|
|[2](../verification/board_test_kit/results_v9/route_gbe_pds_20261220_231400_003.json)|86129|76373|290|429|14.907|13.145|14.195|3.032|1.328|0.081|3.039|
|[3](../verification/board_test_kit/results_v9/route_gbe_pds_20261220_231413_048.json)|86061|76372|289|429|16.197|9.895|13.147|2.887|1.783|0.047|3.039|

[三种子 I/O 核对](../verification/board_test_kit/results_v9/pins_all_gbe.json)的条件结果以 ps 表示。

- DVP 至少需要建立 4076 和保持 3236。
- HDMI 若按上升沿采样，可用时间分别为 3108 和 5855。
- RGMII 可接受采样偏移位于 (1608, 2413)。在恰好 2,000 ps 的假设下，两侧剩余 392 和 413。当前没有扣板级损耗与接收端要求。
- 共 52 个工件与首个内部通过的整机版本相符。构建脚本、清单、绝对路径头文件及单独比较的 PHY 源码不计入此数。原始数据和位流哈希保存在[此组凭据](../verification/board_test_kit/results_v9/board_gbe.json)。
