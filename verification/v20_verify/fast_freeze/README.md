# 720p 三停冻结的合成对照

本目录只验证数值拟合、平面印刷关联和封签等价性。程序现场生成三个几何观测、两套随机印刷纹理和六个双目视角。没有历史回放、现场采集、留存数据或独立 LIVE 尾帧输入。原有 `early_solver`、`early_review` 和 `print_fast` 均保留。

## 接入

在原本执行有限差分的编排层导入 `geometry_v11.v20.fast_freeze`。只替换 `print_fast.Ground.make` 和两处 `differential.fit` 的调用目标。原来的初值、两轮先关联再拟合、独立留出关联、证据生成和异常分支都保留。

```python
from geometry_v11.v20 import fast_freeze

layout = fast_freeze.layout_factory(slots)
p, trace = fast_freeze.fit(layout, slots, cam, layout.start,
                           batched=True, checkpoint=check)
# Existing loop, after its current layout.print_net(..., checkpoint=check)
p, trace = fast_freeze.fit(layout, slots, cam, p, net,
                           batched=True, checkpoint=check)
```

`slots` 使用原有三停的 `still_fast._Residuals` 包装或标准 `readout.Visit`。调用方仍须先通过同箱和同支撑确认、相机同源与 48 个曝光签名去重，保留 `constrained._identity`、`faceprint.confirm`、`ground.describe`、撤销检查、原始计划封签和全部后续独立复核。接口没有常驻线程，也不保存上一停的匹配。设置 `batched=False`、自定义测量类型或超出标准规模时直接交回原有拟合器。

几何行按停排列，每停计算四列共享扰动和本停三列姿态扰动。印刷行保留全部十三列以及双向投影。局部工作区每次拟合单独创建，最大投影数组为 13 × 2 × 12 × 120 × 3 个 float64，合计 898,560 字节。这个数只计该数组，不代表进程峰值。每次关联都重新投影并按对侧斜率模糊、检测和双向跟踪。相关系数沿用 121 点、双精度去均值和原阈值。

## 轻量复测

在工作区根目录用 PowerShell 逐个运行。每次启动前都重新核对可用物理内存和提交余量。以下设置限制到一个处理器，单测也显式限制 OpenCV、BLAS 和身份核验采用单线程。运行结束可关闭本次 PowerShell。

```powershell
$process = Get-Process -Id $PID
$process.PriorityClass = 'BelowNormal'
$process.ProcessorAffinity = [IntPtr]1
foreach ($file in 'test_equal.py','micro.py') {
    $os = Get-CimInstance Win32_OperatingSystem -Property FreePhysicalMemory
    $memory = Get-CimInstance Win32_PerfFormattedData_PerfOS_Memory -Property CommitLimit,CommittedBytes
    if ($os.FreePhysicalMemory / 1MB -le 2.5 -or
        ($memory.CommitLimit - $memory.CommittedBytes) / 1GB -le 7) { break }
    python -B -X utf8 "verification/v20_verify/fast_freeze/$file"
    if ($LASTEXITCODE -ne 0) { break }
}
```

单测仅在本进程单线程的测试调用内临时绑定两个接口，从原有 `early_solver.freeze` 走完整流程，退出测试即恢复。生产接入直接传上述函数，不做全局替换。测试逐字节比较残差、十三列差分、迭代结果、条件数、协方差摘要、点对、相关系数、完整计划与摘要，单独检查留出图为空、重复签名、轴倒置、印刷关联不足和撤销。

`micro.py` 先各预热一次，再做六轮顺序交替的配对测量，每轮确认完整计划字节仍与基线一致。输出各段中位数。数值段合计包括形状和两轮拟合，关联段合计包括两次训练和一次独立留出。外层总时长还含单线程身份核验和封签。各段中位数不能直接相加，不能据此推算有并发接收、独立复核和画面刷新时的最终延时。

## 本机合成记录

8 项测试通过。两轮训练各有 10 对关联，每次冻结的计划字节一致，SHA-256 均为 `61d491a64f921368a3d202dfa1fe8a88fc16965db86c4f9466af441d7ec14808`。本机最后一轮微测的中位数如下。

| 范围 | 基线 ms | 新实现 ms | 用时降幅 |
| --- | ---: | ---: | ---: |
| 数值拟合 | 55.409 | 35.288 | 36.3% |
| 印刷关联 | 70.241 | 62.132 | 11.5% |
| 求解分支 `fit_ms` | 129.290 | 101.017 | 21.9% |
| 单线程冻结全程 | 139.769 | 109.976 | 21.3% |

身份检查沿用原实现。计时只反映此组合成样例，未测实际接收与求解并发时的线程争用，也未验证实物身份或精度。
