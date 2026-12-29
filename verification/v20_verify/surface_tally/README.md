# 单帧第二面归因

在真正运行 `Confirm.challenge` 的 Python 3.12 线程里包住原有循环，保留原来的输入、结果消费与时间检查。以下示例假定仓库根目录和 `software/host_pc` 都在模块搜索路径内。

```python
import json
from verification.v20_verify.surface_tally import observe
with observe() as audit:
    for ring, meta, data in verified_inputs:
        result = automatic.update(ring, meta, data)
print(json.dumps(audit.report(), ensure_ascii=False))
```

也可用 `observe(confirm)` 只看一个实例。观察器使用 CPython 的 `sys.monitoring`，只记录当前线程的最终返回或异常。全局异常事件按代码对象和线程过滤。退出后注销回调。它不替换方法、不补测、不持久化图像，不改变调用方异常处理。含诊断的时间不用于吞吐验收。

- `totals` 的 `challenges = ok + rejected`。成功表示当前几何复核返回，后续时效、静止票和实际发布另计。首个拟合失败而平移后成功只记一次 `registered_ok`。
- 只有最终 `lost_second_surface` 才复算各面。`lost.translated` 使用实际平移后的地址、预测和参考，`lost.zero_shift` 表示配准位移为零，`lost.initial` 表示最终失败仍在原地址且没有取得位移。三项相加应等于第二面丢失次数。
- `anchors` 用本次上下文内的顺序号区分锚点，记录采样策略、支持面点数、拒绝及成功次数。成功的拟合残差、轮廓误差和投影变化以千分之一像素累计。
- `faces` 按初始或平移地址及面轴汇总。`x0..3`、`y0..3` 各有候选、强点、内点累计数和最小达标余量。负余量表示缺点。`fail.*` 允许重叠，`first.*` 仅统计首条未满足条件。覆盖达标才累加 `geometry_checks` 及残差中位数绝对值、MAD 折算值和漂移。`report(detail=True)` 另含分锚点的 `anchor_faces`。
- 排除 `diagnostic_errors`、`unattributed`、`native_disagreement`、`portable_disagreement` 非零的报告。确认 `native_audits + portable_audits = lost_second_surface`。不一致计数核对最终拒绝、各面票数、残差和权重，未对成功帧另做投票。

短测使用 `python -s -B -X utf8 verification/v20_verify/surface_tally/test_surface_tally.py -v`。原生测试在本目录临时编译现有 `fast_track.cpp`，退出自动清除，不读取已安装 DLL 或采集记录。
