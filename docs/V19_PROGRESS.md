# PG200 离线优化与整机门槛

2026-12-25。工作起点 `1ae262d`，实测口径见 [V18](V18_STATION_REVIEW.md)。以下挑战线用于团队验收，不代表官方评分标准。当前阶段不使用开发板，不打开封存盲测。

|项目|已知起点|挑战线|
|---|---|---|
|自动建模|走廊开发静态 19/21 出模型，0/6 空地误报。旧现场摘要未记录成功自动发布|每档至少 20 次独立摆放，停稳至三边输出 P95 ≤ 1 s，成功率 ≥ 95%。移出后 250 ms 内撤销，空场及遮挡反例零错误发布|
|三边精度|有完整尺量的 10 组中 2 组三边同时达标，含体积与中心距为 0 组|0.5、1、2、3 m 每档独立实拍三边通过率 ≥ 95%。沿用 1、1.5、2、3% 严格上限，增列 0.8、1.2、1.5、2% 挑战线。拒测计入分母|
|全链路|直连屏彩色取景约 42 FPS。较早完整深度版本电脑端单次约 16.34 FPS|42 档每 10 s 至少 400 个完整新帧，开测量后持续 10 min。单报有效深度、屏显、定位、三边次数、停顿及坏包。60 档需先过线速和核心时序|

## 找文件

* `software/host_pc/geometry_v11/` 放计量、接收和工作站源码。验证脚本集中在 `verification/v11_verify/`，本轮新增项放入 `verification/v19_verify/`。旧方案保留以便对照。
* FPGA 工程从 `hardware/fpga_core/`、`hardware/fpga_sys/` 和 `hardware/pds_board_vga64/` 查找。[显示版](V16_DIRECT_PANEL.md)与[完整深度候选](V17_DIRECT_DISPLAY.md)适用范围不同。
* 已收纳旧 PDS 启动日志、根目录临时工程、旧仿真程序和排版检查图，共 361 个文件。原路径、归档路径、大小和 SHA-256 逐件记录于本地 `02_归档/local/20261225-workspace/_inventory.csv`，移动后重新校验。保留原始采集、固件、校准、正式报告与有效仿真工作目录。新增运行产物放 `.sim_out/v19/`，含实拍的演示交付物留在本机 `output/pdf/`。
* 源码同步覆盖已有的行偏差工具、分区静止试验和地面采样试验。它们有独立测试，未自动切换生产标定或在线算法。

## 已复核的离线基线

工作目录为仓库根目录。原生加速库、E97 开发记录及 E98 开发夹具在本机保管。后两项依赖分别对应原始 27 组和已落盘的相位注入。缺失时应明确失败。

~~~powershell
python -s -B -X utf8 verification/v11_verify/test_lattice.py
python -s -B -X utf8 verification/v11_verify/test_scoped_motion.py
python -s -B -X utf8 verification/v11_verify/test_studio_batch.py
python -s -B -X utf8 verification/v11_verify/test_row_error.py metric_20261223_025546_003880
~~~

以上四次检查通过。回放合并摘要 `acf6e2b7cb82a8203f737d86f71ea28a32c422acbf816f453ad081f80305f07e` 与基线一致。±0.45 px 人工垂直偏移试验中，逐帧估计中位数的最大偏差 0.02092 px。这个数字衡量行差诊断器，不能当作实拍标定误差。
