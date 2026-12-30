# E99 主立面候选生成的独立对照

目标在 `track_seed.pairs` 的 `checkpoint("columns")` 后至 `fit_rows` 前。只对照 `cold_sides.Grouped.hypotheses`。原 `accumulate`、`cold_groups.modes/triples`、按分数稳定排序、2 像素去重、默认前 10 和后续拟合均不改。保留每模式最多 16 组三元组的完整评估。仅供验证，不启用、不审批、不修改全局函数。

- 原主立面的填充跨度、半像素网格、51 层、峰值门槛及间距全部保留。`rim_transitions` 取 `reach=0`，直接累计 51 行，省下 51×宽度的双精度高度阵列。符号在掩码之前统计，先逐行除以 20 并限幅，再以相同顺序累加。21 档有序直方图保留中位值。
- 每次生成只建一次切平面基和双眼轮廓缓冲。每组三元组只求一次 `Profile.position`，反、正两条轮廓共用，先屋顶再接地，均通过原门槛才构造三维框。复用 `angles.Search.box`，仍调用 `measure.geometry`。轮廓使用 `scans.Scans.outline` 的 7×35×13 固定网格和原 OpenCV 插值。禁用补充立面的分区峰值、七角搜索、提前剪枝和取前三策略。

## 单独验证

需要 Win64 已校验的 optics、cold_kernel、cold_math、rim_native。缺失或签名不匹配直接报错。不会编译、起助手、读样本或写结果。加载已有 DLL 需由具备权限的验收者执行。

```powershell
python -B verification/v20_verify/fast_generation/synthetic.py --timing
```

使用 `rim_accelerate.budget` 的单核低优先级和 171 MiB 作业限制。复用 `rim_batch.test_batch.scene` 生成的普通、条纹、倾角与平灰负例。每例必须有模式，普通例必须有入选候选，平灰例必须没有。去掉 `--timing` 可只验等价性。计时先各预热一次，再交错 4 对，输出两组中位毫秒与逐对节省中位毫秒。只测候选生成，不含拟合、等待并行助手、冷加载或整机帧率。

在已有隔离驱动中把 `software/host_pc` 和 `verification/v20_verify` 加入导入路径，在当前进程初始化时调用一次 `rim_native.load()`。不要跨进程传 DLL 对象。

```python
from geometry_v11.v20.reentry import cold_math, rim_native
from geometry_v11.v19 import cold_sides
from fast_generation import compare, provider

candidate = provider.Grouped(rim_native.load(), cold_math.load())
# base 为原 native.Chart。nominee 为同一窗口已 attach 的私有 Nomination。
cols = cold_sides.Grouped.accumulate(nominee, *ev.observed)
stats = compare.compare(candidate, base, ev.eyes, cols, repeats=4)
```

`compare` 对同一组列分别创建新私有图表。先按模式检查峰值、所有三元组上下边界的分数和位置、投影框、轮廓字典、总分或数值拒绝类型和原因，再对照两条实际调用返回的全部有序候选。数值比较类型、形状、dtype 和字节，不设容差。任一差异抛出异常。若选择进一步做整链对照，仅对原本使用 `cold_sides.Grouped` 且已附加 `cold_math` 的主进程，用此实例作为 `track_seed.pairs(..., probes=candidate)` 的参数。此接口不修改生产分发。整链还需确认候选证据、原拒绝和撤销时序，并查看主分支是否比并行补充立面更慢，才能判断实际收益。

### 构造输入的首轮结果

Win64、NumPy 2.0.2、OpenCV 4.10.0，四组均通过字节对照。工作集峰值 87.39 MiB，Job 93.35 MiB。每臂中位与成对差的中位分开列。

| 输入 | 选出候选 | 原生成 ms | 共享几何 ms | 成对节省 ms |
|---|---:|---:|---:|---:|
| 普通 | 1 | 6.12 | 5.18 | 0.94 |
| 条纹 | 10 | 43.78 | 33.68 | 9.48 |
| 斜地面 | 0 | 4.91 | 4.56 | 0.36 |
| 平灰 | 0 | 4.22 | 3.20 | 1.04 |

只改善了合成单段，不启用工作站分发。整体决策还需核对[三支路的并行上界](../primary_cost/README.md)。
