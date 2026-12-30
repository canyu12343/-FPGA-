# VGA 补充立面冷搜的同窗对照

这是独立的离线实验。入口只处理调用者已有的一组 640×480 Q6、资格掩码和双眼灰度平面，沿用该窗地面。没有输入文件选项、采集、历史框、跨窗缓存、发布及评审权限。只对照 `parallel_nomination._compute("rim", ...)`。现场程序不会加载这里的文件。

## 合成自测

从仓库根运行以下命令。只需要本机已有的 Windows x64 MinGW、NumPy、OpenCV 和 SciPy。

```powershell
python -s -B -X utf8 verification/v20_verify/rim_batch/test_batch.py -v --timing
```

去掉 `--timing` 只做正确性及一次分层对照。脚本限制单核、单计算线程、低优先级、Windows Job 合计提交上限 190 MiB。可用物理内存不足 2.6 GiB 时中止。编译阶段顺序执行，临时文件限于本目录，退出卸载 DLL 并清理。自测直接构造私有的 `Nomination`，在本次 DLL 中使用项目原有的列投影、列累积、水平条带、几何残差内核，不连接部署环境。

## 在已获准的离线对照程序内调用

把本目录及 `software/host_pc` 加到该程序的导入路径。调用者保持原有的不可变输入、来源校验、撤销和审计。先在计时外建立一次 `trial`，只在上下文内使用对象。下面的 `args` 沿用原 helper 的 5 个实参，`chart` 是当前窗的 `native.Chart`，`planes` 顺序为 `(q, valid, gray_l, gray_r)`。调用者提供本来就要使用的 `kernels`、`use_native` 和 `check`。

```python
import batch
from geometry_v11.v20.reentry import parallel_nomination as pn

args = chart, planes, kernels, use_native, check
with batch.trial() as probe:
    baseline = pn._compute("rim", *args)
    proposal = probe.compute("rim", *args)
    old_rows, old_stats = probe.measure(*args, accelerated=False, cycles=True)
    new_rows, new_stats = probe.measure(*args, accelerated=True, cycles=True)
```

每次调用从头计算，先逐层检查全部返回值及顺序，再采计时。可用同目录 `test_batch.exact(unittest.TestCase(), baseline, proposal)` 作递归逐字节比较。保留空列表、异常原因和撤销检查点。实际对照将两侧顺序交错，计时只包围单次 `_compute` 或 `probe.compute`。不要把编译时间或重复对照计入首次恢复。两次 `measure` 用于定位热点，有额外的读钟成本。取消、超时及异常均交给原调用者处理。

`ms` 是墙钟毫秒。`cycles=True` 另给 Windows 当前线程的百万周期数 `mcycles`，用于识别调度干扰，不把周期数折算成毫秒。`calls` 为各函数调用数，`work` 为加速侧实际处理的投影点、三元组和拟合元素数。分段如下。

| 字段 | 计入工作 |
|---|---|
| columns / modes | 原始 Q6 列累积 / 高度与深度分组 |
| transitions | 投影、双眼响应及峰值保留 |
| profiles / ranking | 19 角度拟合 / 除该拟合之外的评分与排序，小峰组直接走原实现 |
| angles | 每个三元组的细化角度、脚线、顶线与轮廓 |
| geometry | 每次原始 `bootstrap.evaluate`，含拒绝 |
| total | 包含上面各项、准备和迭代开销的完整补充立面 helper |

## 等价边界

- 扫描沿用 `cold_scan.cpp` 的双眼投影、1/32 像素插值和有效区。51 行的中位数符号由严格多数决定。先计算原始符号，再按有效掩码和幅值截断计算能量。截断后只剩 21 个幅值，直方图求中位数，逐行浮点加法次序不变。所有平移仍执行投影，射线越过相机后方仍拒绝。
- 三元组保留原角度、三角函数、排序和筛选。相同中点的左右支持集各自嵌套，所以左右计数同时相同时可复用拟合数值。三元组分数和名次仍分别计算。只在所有隐含视差严格小于原填充值 10000 时，对有效位置直接取上中位数。其余归约保留所有零权重位置，模拟 NumPy 的连续双精度分块求和。装载时验证多种长度的结果，发现差异即中止。
- 小峰组、非标准数组、定制投影和范围外输入在各自入口沿用原函数。没有改变门槛、保留数、七角度搜索、几何求解、竞争否决和八帧见证。函数副本仅在实验对象内持有，不覆盖共享模块。回退只需继续调用原始 helper。
