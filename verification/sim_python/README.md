# 黄金模型与算法实验

[工程首页](../../README.md) · [RTL 内核](../../hardware/fpga_core/README.md) · [当前精度与限制](../../docs/V18_STATION_REVIEW.md)

先判断要回答的是定点实现是否一致、几何方法能否成立，还是实物量得准不准。这三件事需要不同的输入和评分方式。

| 任务 | 入口 | 建议对照 |
|---|---|---|
| 排查 RTL 与定点模型差异 | [早期立体模型](stereo_golden.py) · [V5](stereo_v5_golden.py) · [V6](stereo_v6_golden.py) · [V6.1 生产链](rtl_prod_golden_v61.py) | 逐像素比较定点码、掩码和坐标，记录参数与边界处理 |
| 检查标定和插值 | [calib_and_lut.py](calib_and_lut.py) · [测试向量](vectors/) | 分辨率、眼序、网格、校正残差 |
| 复现实验 | [早期基准](contest_benchmark.py) · [V5](contest_v5.py) · [V6.1](contest_v61.py) · [V7.1](contest_v71.py) · [V8](contest_v8.py) | 比较时使用同一开发输入、统计口径和失败分母 |
| 核实真实几何 | [静态实物记录](../../docs/reports/measurement/V11_CORRIDOR_COMPARISON.md) · [当前工作站](../../software/host_pc/README.md) | 先锁定预测，再按独立尺量评分，报告拒测及无法观测的方向 |

## 数据边界

训练与开发场景可做消融。正式盲测组和未见集不得用于调参、筛样、挑姿态或选择报告结果。保留冻结参数、代码摘要与评分日志，按既定规则独立验收。严禁用已知箱体尺寸反推预测结果。

部分早期脚本直接写入固定报告或向量。运行前先看目标路径，避免覆盖原始基线。需要了解旧工具的用途可看[早期说明](https://github.com/canyu12343/-FPGA-/blob/7d9b16c00a8dbfee97e90752f4032f9f61e84334/sim_python/README.md)。
