# 冷启动双目轮廓对照

只在本机单线程验证进程中使用。沿用 `software/host_pc` 的导入路径，并把本目录放入模块搜索路径。编译和卸载均在计时外。本目录的临时子目录随上下文自动清除。

```python
from geometry_v11.v20.reentry import parallel_nomination
from geometry_v11.v19.work_cut import uninterrupted
import fast_probes

planes = (*ev.observed, *ev.eyes)
def rim():
    return parallel_nomination._compute(
        "rim", chart, planes, kernels, use_native, uninterrupted)

with fast_probes.trial() as probes:
    before = rim()
    with probes.enabled():
        after = rim()
```

`chart` 是同一窗口的原始 `native.Chart`。两次调用分别创建短生命周期的 `Nomination`。沿用该窗口的 `kernels`、`use_native` 选择及未经改动的观察数组。两次分别捕获原有拒绝原因，逐项对比有序候选、轮廓分数、几何浮点字节及拟合证据。主立面可同样在串行进程调用现有 `cold_seed.prepare`、`cold_math.attach`（按原选择）、`cold_sides.Grouped` 与 `track_seed.fit_rows`。计时交替先后顺序。不要在同一进程运行其他求解或复核，`enabled()` 会临时替换两个模块函数，退出即还原。它不会影响已经启动的独立子进程。也可直接调用 `probes.outlines` 或 `probes.extract`。

提名仍使用原来的列、模式、三元组、方向、边界、候选次序和求解。加速范围是 `facets.outlines` 与 `lines.extract` 共用的两眼 35 点投影和法线扫描。法线上的双精度坐标沿偏移单调，两个端点决定整段是否在有效域。平行线遮挡仍逐点逐眼检查。沿用 OpenCV 的 float32 映射与边界插值，轮廓强度按原式生成的 256×8 对照表取值。保留 NumPy 原先的均值、极性选择和加权偏移归约。只缓存六个面可见性位所决定的边拓扑。

```powershell
python -s -B -X utf8 verification/v20_verify/nomination_speed/test_fast_probes.py -v --timing
```

合成短测用已有的双墙几何生成器，全部图像只在内存中产生。分支时间包含便携采样、七个方向和拟合，未使用站点 DLL。按每条分支分别统计 `outlines` 和 `extract` 调用次数，再用相应单次耗时差估算。箱顶路径不经过这两个函数。并行墙钟应比较三路完成时间的最大值，另计汇合后的完整见证及复核。

## 实机补充立面搜索耗时

8 个独立实机窗口，1 个先因地面不一致拒绝。余下 7 个取同一输入交替执行，两次搜索的候选几何一致。串行对照的分支耗时中位数从 115.6 ms 降到 107.4 ms，7 次中也有耗时增加的窗口。仅计额外立面分支，其他支路与它并行，不能把差额直接当成整机收益。暂不增加生产端的动态库依赖。
