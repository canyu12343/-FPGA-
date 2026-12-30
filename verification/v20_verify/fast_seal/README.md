# 三停冻结后的独立复核

[fast_seal](../../../software/host_pc/geometry_v11/v20/fast_seal/__init__.py) 提供两个可选入口。只使用已冻结的候选、原相机及各停独立留出的三张 LIVE。无额外线程、原生库、跨停缓存或授权接口。保持原求解器、计划字节、交付时钟、展示期限和撤销路径。

## 接入位置

在驱动封存依赖前导入新包，确保 `__init__.py`、`rows.py` 和 `bands.py` 都出现在版本清单。以下两处可独立接入。

```python
from geometry_v11.v20 import fast_seal

# EarlyBook._review, immediately after _seal and the existing checkpoint
stats = {}
result = fast_seal.review(plan, held, independent=True, originals=originals, stats=stats)

# Optional replacement for upright.window.support in Check.build
inner, count = fast_seal.support(model, cam)
```

保留原 `review_once.Original` 构造、弱引用、内存地址和只读字节存储核验。匹配失败时完整重算。保留复核后的 `del held, originals`、撤销检查、`floor_shift.guidance`、当前帧检查和运动许可。生成 `series_sha` 前把复核器标为 `fast_seal`。复核内容可以逐字节比较，复核器名称与计时另记。禁止用合成通过代替当前帧放行。

`stats` 为可选的本次调用计数字典，单独存入运行日志。不要放入计划或复核摘要。每次新建空字典，数值为本次累计，缺少的计数视为零。

| 字段 | 口径 |
| --- | --- |
| `rows`、`dense` | 直接按行求解与回到原网格扫描的候选数 |
| `reused`、`rechecked` | 通过不可变匹配复用以及重新核验的独立模型数 |
| `sparse_ms`、`support_ms` | 历史探针与完整双眼支撑探针的构造时间 |
| `band_sites_ms`、`mask_ms` | 两侧边带与地址准备、逐张重新计算可信标记 |
| `witness_ms` | 原探针、完整探针、外侧否决和逐帧记录 |
| `wall_ms`、`thread_cpu_ms` | 整次复核墙钟与调用线程 CPU。Windows 线程时间较粗，单次可能略大于墙钟。不能把两者直接相减作为精确调度等待 |

## 等价条件

1. 每一行与四个半平面的交集是一个连续区间。沿边的内向方向定位整数端点，再按原不等式验证相邻像素。左右边距分别为原定的 5 和 6 像素，纵向都为 5。
2. 平面视差在像素坐标下为仿射函数。当水平斜率严格小于 1 时，`x - rint(pred)` 随整数 x 单调不减。分别求首次到达右区间下界、首次越过上界的左图 x，再用实际射线和取整结果复核相邻位置。半像素附近、投影退化、条件不足或端点不确定会整次回到 `upright.window.support`。这些调度判据不能放行像素。
3. 以行累计长度定位原来的 `rint(linspace(...))` 排名。沿用同一 12 像素下限、每面最多 768 点、原网格编号和 `hd_probe.Probe`。几何构造过程不读取见证图像。
4. 每个候选的两条外侧边带只建一次。历史探针、完整探针和两条边带所有读址的并集，每张 LIVE 都重新调用 `wire.reliable` 覆写。每条边带仍考察法向偏移 11 到 26 的全部 16 个位置。每组 8 个位置中至少 4 个满足条件才算覆盖一行，整带及覆盖行数都必须严格过半。两侧都延续才否决。轮廓不完整时由原外侧函数给出拒因。
5. 冻结模块没有可传入的探针构造参数。新入口保留了逐停调度和有序否决的独立实现，复用原数据校验、独立票核验、历史探针、完整探针判定和异常回落。原规则变更后必须重新做差分。

## 低内存合成对照

在工作区根目录依次执行。Win64 直接启动测试脚本时，采用单线程数学库和 149 MiB 进程提交上限，物理可用须大于 2.5 GiB，系统提交余量须大于 7 GiB。去掉 `--timing` 只执行断言。

```powershell
python -B -X utf8 verification/v20_verify/fast_seal/test_rows.py -v --timing
python -B -X utf8 verification/v20_verify/fast_seal/test_review.py -v --timing
```

5 项支撑及边带测试、4 项完整复核测试通过。40 组确定性随机姿态全部走按行路径，逐字节对照坐标、网格编号、预测视差，另核对近切面、半像素、像素边界、覆盖率恰好一半、无效编码和置信位。完整复核对照三停九张独立构造的 Q6，覆盖无原票、换数组重算、缺解、多重否决、指定两停对照、坏封签、重复存储和非法标志。

| 合成项目 | 原版中位 ms | 新版中位 ms |
| --- | ---: | ---: |
| 1250 mm 单模型双眼支撑 | 14.319 | 3.725 |
| 1850 mm 单模型双眼支撑 | 6.339 | 3.560 |
| 2650 mm 单模型双眼支撑 | 3.838 | 3.201 |
| 1850 mm 三停、六个候选完整复核 | 108.962 | 76.554 |

支撑各交替六轮，完整复核各交替四轮。完整复核复用三张原票，六个候选全部核验，序列化后的完整结果一致，峰值工作集 114.23 MiB，提交 120.70 MiB。此处仅测合成输入，未测实际回放、冻结耗时或最早可见帧。三停是否及时仍以模型收割后没有撤销、当帧检查通过、运动见证及提交都在截止前为准。
