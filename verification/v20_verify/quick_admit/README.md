# 八帧入场的前景复用

[quick_admit](../../../software/host_pc/geometry_v11/v20/quick_admit/__init__.py) 适用于已经过 8+3 关联和入场审核的同一批八张 STILL。接收端在原来的时点调用，接口没有后续 LIVE、前一停模型或帧序列之外的观测。保持原来的历史交付、独立复核和当帧许可时序。

## 接入

在验证驱动导入原来的 `timed` 后，版本扫描之前绑定原读取器。产品包不会导入验证目录。

```python
from geometry_v11.v20.quick_admit import bind

prepare = bind(timed.Joined)

# Inside Engine.prepare, preserving the original log and fallback handling
note = {"fallback": False}
shot = prepare(first, cam, note, checkpoint=self.check)
```

也可在 `import timed` 后直接 `from quick_admit.adapter import prepare`，此时请把 [adapter.py](adapter.py) 也加入验证端版本清单。没有取消回调时可调用 `prepare(first, cam, note)`。每次提供全新的 `note`，原读取器负责填入 `method`、平面和屋顶复核证据。此函数只替代下列调用。

```python
shot = still_fast._prepare(first, cam, lambda s: timed.Joined(s, first, note))
```

原驱动对 `not shot.ordinary` 的后续 `trial.acquire` 恢复、签名比较和记录仍应保留。派生证据中把本次有序扫描与原版后备调用区分开。调用方的 `checkpoint` 可抛出 `RuntimeError` 撤销。为避免把撤销当成光学拒绝，回调抛出的数值异常也会转为 `RuntimeError`。

## 等价范围

- 沿用 `still_fast._prepare` 的 8 帧检查、种子、部分解、训练与复核拆分、轮廓和支撑提取。普通、平面、屋顶三条分支仍由原 `timed.Joined` 实现。
- `Ordered.foreground` 保留原洪泛顺序，只扫描当前行尚未占用的种子。完整批次的点云只读，同一调用内从墙面切到屋顶时复用一次。没有跨批次缓存。
- `copy(profile.s)` 返回底层原始场景的浅副本。平面和屋顶的两个四帧分组仍各自生成左右眼均值、有效掩码和 Q6 中位数，沿用原有一致性检查。半组不继承完整批次的点云缓存。

## 合成复核

在仓库根目录执行以下命令。Windows 单进程用项目已有的内存保护，提交上限 149 MiB，物理或提交余量不足时会拒绝启动。去掉 `--timing` 可只测等价和撤销。

```powershell
python -B -X utf8 verification/v20_verify/quick_admit/test_quick.py -v --timing
```

四项单测通过。测试用 64×80 的合成数组，替换场景构造和昂贵的光学求解，实际执行八帧签名与变化检查、原分支切换、两路半组读数及一致性检查。普通、平面、屋顶、平面不一致转屋顶、屋顶不一致拒绝五种路径的返回描述、签名、训练与复核图和 `note` 均与原调用一致。另测前景次序、故障、重复眼图、撤销和缓存释放。

下表只计前景提取。固定 180×320 的稀疏网格，中央放一个合成矩形。两种实现交替先后顺序，各跑六次，表中为中位毫秒。第二次调用模拟墙面转屋顶，计两次之和。每次都在计时外逐字节比对点云。该次峰值工作集 99.35 MiB，提交 104.25 MiB。

| 矩形网格数 | 原一次 | 新一次 | 原两次合计 | 新两次合计 |
| --- | ---: | ---: | ---: | ---: |
| 48×30 | 3.062 | 1.719 | 5.999 | 1.720 |
| 112×72 | 7.639 | 2.190 | 15.566 | 2.191 |
| 200×130 | 20.568 | 2.780 | 42.554 | 2.781 |

收益取决于种子密度和是否转入屋顶分支。以上数字不含真实光学求解、联合复核和显示，无法推断整机帧率。正式对照应核对完整的逐停审计记录、曝光签名、计划摘要、联合复核和否决证据，另报首个按时联合许可及其帧号。
