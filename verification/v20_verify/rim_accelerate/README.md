# 补充立面冷搜的同窗对照

仅供离线差分实验。入口接收当前 8 帧已经生成的 VGA 观测平面，不能采集、写入或发布模型。工作站、产品代码和已登记的 DLL 均未修改。目标是缩短 `parallel_nomination._compute("rim", ...)`，评估时还要另算等待第八张、并行汇合及后续复核的时间。

## 复现

在仓库根运行。使用本机原有的 Windows x64 MinGW 和已校验的 VGA 投影、列扫描、冷搜数学 DLL，缺少它们时直接停止。仅在本目录临时构建实验 DLL，退出时卸载并清理。测试用一个逻辑核、一个计算线程、低优先级，整个 Windows Job 的提交上限为 171 MiB。可用物理内存不足 1.2 GiB 或提交余量不足 7 GiB 时退出。

```powershell
python -s -B -X utf8 verification/v20_verify/rim_accelerate/test_probe.py -v --timing
```

去掉 `--timing` 只检查正确性及一次分段测量。7 项合成测试覆盖列筛选范围、双眼倾斜投影、七个角度、并列残差、入选射线、每个进入几何复核的候选及其拒因、完整结果、拒绝与四个撤销位置。数字逐项核对类型和字节，保留原顺序。

## 改动与边界

- [vga.py](vga.py) 先对全部有效原生点投票。仅裁掉不可能产生响应的连续空行，始终保留原始 384 列。质量响应的支持半径为 7 行，判断局部最大值再看 6 行，外侧另留到 20 行。原图上下边界仍然使用原边界条件。计算脚线时加回全局行号。
- [angles.py](angles.py) 仍按七角度的原顺序拟合。三角函数与点积分别沿用标量和一维调用。同一方向共用一次轮廓坐标和地面基向量，调用原始双眼条带内核、原几何校验和相同分数上界。不跨三元组剪枝。
- [tile_order.cpp](tile_order.cpp) 按行处理 7×7 格。当格内至少有 3 个合格点时，取按残差、原序号排序后下标为 `n//2` 的原始点。相同残差按原输入次序取点，格子按行列顺序输出。完整的支持比例、误差离散度和原始射线计算均保留。调整和单平面对照各自重新取证。
- [probe.py](probe.py) 只在一个私有对象上组合上面的计算、[前一轮列扫描及初筛](../rim_batch/batch.py)和[双眼轮廓与线段](../nomination_speed/fast_probes.py)。保留原求解器、几何阈值、竞争关系、原帧见证和撤销。非 VGA、非原生对象或未启用原生数学内核时调用旧函数。不要在 `trial()` 外使用已卸载的实验对象。

## 2026-12-30 本机小样本

同一份合成图以 3 种顺序轮换调用三个版本，各自的墙钟中位数如下。计时只包住完整 rim 调用，构建、比对均在外。NumPy 1.26.4，OpenCV 4.10.0，进程工作集峰值 96.53 MiB，整个 Job 提交峰值 119.28 MiB。

| 场景 | 几何候选 | 旧版 ms | 上轮 batch ms | 本次组合 ms | 本次相对旧版缩短 |
|---|---:|---:|---:|---:|---:|
| 素面通过 | 1 | 116.57 | 136.59 | 84.14 | 27.8% |
| 条纹拒绝 | 3 | 213.19 | 175.94 | 153.99 | 27.8% |

另做一次带分段读钟的同窗比较，当前线程的百万周期数分别由 229.91 降到 160.40、399.16 降到 264.86。条纹组的列累积为 43.21 → 17.59，角度和轮廓为 95.01 → 55.99，几何复核为 141.48 → 118.22。现场调度会影响墙钟，不能将此处变化直接换算为实际恢复时间或帧率。

## 经授权后实机如何比

沿用已有同窗脚本的原输入、来源校验、连续性、CRC、内存检查及交替顺序。在该脚本的独立副本中，把 `from rim_batch import batch` 改为 `from rim_accelerate import probe as batch`，其余 `batch.trial()` 和 `probe.measure(..., accelerated=flag, cycles=True)` 的调用签名不变。模块路径仍为 `verification/v20_verify` 和 `software/host_pc`。只在开启接收前编译一次，不要在求解计时段中编译。

建议在原有两次调用前检查 `probe.accepts("rim", chart, inputs, kernels, True)`，避免回退误记为加速。保留两边所有检查点与拒因。可在原同窗脚本内用下面的方式对比，无需写出图像或点云。

```python
import unittest
from rim_batch.test_batch import exact

assert probe.accepts("rim", chart, inputs, kernels, True)
versions, checks, details = {}, {}, {}
for flag in (bool(i % 2), not bool(i % 2)):
    checks[flag] = []
    def observed(where):
        checks[flag].append(where)
        checkpoint(where)
    versions[flag], details[int(flag)] = probe.measure(
        chart, inputs, kernels, True, observed, accelerated=flag, cycles=True)
exact(unittest.TestCase(), (versions[False], checks[False]), (versions[True], checks[True]))
```

计入两边成功、空候选或数值拒绝的窗口，核对同一拒因，遇到撤销按原控制器传播。比对时只让原版列表进入同一次后续裁决。单独测时用原始 `pn._compute("rim", ...)` 和 `probe.compute("rim", ...)`，交替先后。记录 rim、箱顶、主立面及汇合的独立耗时。若要证明实际恢复变快，仍需用原站点独立测试从缺帧后首张完整输入至再次确认的时间，本实验没有接入站点。
