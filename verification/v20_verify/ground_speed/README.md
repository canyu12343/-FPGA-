# 双立面路径的地面投票

在实机增强模式启用 `-ParallelCold` 且本机已有同版本构建时使用。参考路径、固定离线求解器及已有网格均不变。构建只在本机显式执行一次。源码、数值适配、编译选项或地面采样规则变化后需要重新构建。若当前版本没有构建或不支持原生内核，工作站仍可按原算法计算。校验文件不一致时拒绝载入。

```powershell
python -s -B -X utf8 software/host_pc/geometry_v11/v20/reentry/cold_math/binding.py
```

[分格投票](../../../software/host_pc/geometry_v11/v20/reentry/cold_math/tile_votes.cpp) · [地面共识](../../../software/host_pc/geometry_v11/v20/reentry/ground.py) · [实机入口](../../../docs/V20_LIVE_BOARD.md)

## 独立同输入对照

仅供单线程本机验证。沿用现有 host_pc 导入路径和 native 后端，在计时外执行一次编译。可把本目录加入验证进程的模块搜索路径。

```python
from geometry_v11.v20.reentry import ground
import fast_ground

with fast_ground.trial() as candidate:
    a = ground.fit(evidence, cam, motion)
    b = candidate.fit(evidence, cam, motion)
```

分别捕获两次 `panels.Rejected`，逐组比对拒绝原因或全部 stats 与 chart.scan 字节。还可对 slot 1、2、0 分别调用两边的 `sample(evidence, slot, cam)`，核对前三个数组字节和第四项生成器的初始状态。原实现和候选交替先跑，单独记录首组及稳态耗时。遇到差异立即报告，禁止按结果挑选分支。退出上下文后候选失效，临时编译文件自动清理。

只替换 VGA 连续 Q6 与布尔掩码的抽样。用原 NumPy 算式生成相机查表，逐格按码值与格内像素序号选下中位数，原顺序累加双精度票权。保留两个 75 格检查和 3 票下限。fit 的两个独立四帧窗口和最后的八帧复核显式使用同一采样方法。原有 score、求解、覆盖与两半否决保持原样。相机查表不含图像数据。非支持布局或非严格递增查表使用原抽样。

```powershell
python -s -B -X utf8 verification/v20_verify/ground_speed/test_fast_ground.py -v --timing
```

短测在私有临时目录编译原 `rays.cpp` 和抽样内核，使用合成输入核对每轮正规方程和最终结果。在 NumPy 1.26.4、2.0.2 分别完成 7 项，含非连续内存回退。该命令不使用板子。

## 实机差异与限制

固定位置，原图和视差只保留在内存。对 10 个不重叠的实机八帧窗口，30 份抽样及随机数初态一致，10 份地面参数和扫描数组一致，整段地面求解中位从 62.749 降至 41.276 ms。另一批 8 个窗口同时比较完整提名和复核，原串行与并行新算法各得到 4 个相同解、2 次地面不一致和 2 次运动拒绝。成功组单次独立求解中位 543.8 和 324.7 ms，其中包含并行搜索的收益。

实际启用识别并做受控缺帧，8 次全部建回。中位 943.1 ms，P95 1065.1 ms，最大 1081.3 ms。6 次先等待了额外的曝光窗口，取到新输入不等于窗口能通过地面和运动复核。不能把另一轮中位 783.8 ms 当作同输入，也不能把局部提速说成已解决了掉帧恢复。
