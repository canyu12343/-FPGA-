# `/sim_python/` — 成员 C：Python 黄金模型、标定与向量生成目录

本目录存放双目棋盘格标定、浮点/定点黄金立体匹配模型、Verilog Testbench `.hex` 测试向量生成器与 UDP 回环测试源。

## 脚本清单
- `calib_and_lut.py`：双目棋盘格标定、极线校正竖直残差核查（`0.1510 px < 0.25 px`）、`16×16` 压缩网格 LUT（`Q12.4`）生成与双线性定点数参考实现。
- `stereo_golden.py`：Phase 2A、Phase 2B 与 **冲冠 5b/6b BRAM 折叠版（AD-Census + Edge-Aware 4 路 SGM + 独特性 + 1/16 亚像素 + LRC + 5×5 中值 + Guided 空洞补全）** 定点黄金模型 + `.hex` 向量与 `turbo_lut_256.hex` 导出。
- `udp_loopback_sim.py`：契约 3 UDP 协议发包模拟器与 Verilog 黄金包导出（`58B, CRC=0x0C05`）。
- `contest_benchmark.py`：12 组全工况（4 距离 `0.5/1/2/3m` × 3 光照正常/强光/暗光）精确双目针孔光线追踪 + FPGA 冲冠定点模型 + 3D PCA 精度压测脚本，自动产出 `docs/BENCHMARK_REPORT.md` 与 `docs/benchmark_charts.png`。
- `lint_verilog.py`：纯 Verilog-2001 静态语法与工程红线检查器（覆盖 `fpga_core/`、`fpga_sys/`、`pds_championship/` 全部 31 个文件）。
