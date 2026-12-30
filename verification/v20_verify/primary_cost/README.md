# E97 主立面耗时与分工上界

在仓库根目录使用原 [rim_overlap](../rim_overlap/README.md) 对照的 Win64、CPython 3.12+ 和已登记的 DLL。没有编译步骤。纯标量单测只依赖标准库。

```powershell
python -s -S -B -X utf8 verification/v20_verify/primary_cost/test_scalars.py -v
python -s -B -X utf8 verification/v20_verify/primary_cost/run.py primary_a
```

第二条只接受短标签，固定读取已授权的 E97 匿名开发窗和已封存的 27 个 `two_walls` 决策。使用 [study.py](../rim_overlap/study.py) 的代码、库与环境绑定、内存检查、原子发布和前缀复核。单进程、单逻辑核、Idle、数学库和 OpenCV 单线程，Job 上限 275 MiB，启动物理可用须大于 1.9 GiB，逐窗不足 1.55 GiB 停止，提交余量至少 7 GiB，磁盘空闲至少 10 GiB。

结果写入 `.sim_out/v20/primary_cost/primary_a/`。中断后原命令可续算。也可把上次 START 或 measured 行末的完整摘要赋给 `$sha` 再执行下列命令。已完成窗重新核对身份与推演结果，跳过求解。数据、前缀、环境或代码变化会停止。

```powershell
python -s -B -X utf8 verification/v20_verify/primary_cost/run.py primary_a --resume $sha
```

## 实测

27 个最终决策逐字节相同，进入提名的 24 窗及原有 rim 检查点数量、命中数、地面、两分支结果均对上，才写 `comparison.json` 并输出 SEALED。未进入的 3 窗按拒因单列。每窗仅调用一次已登记的原生 rim，一次 lid，再由原 `track_seed.pairs` 生成、拟合和裁决。单次实验不重复做原始 rim 与原生 rim 的候选对照。候选和检查点的有序摘要只供后续核验，原决策文件没有逐行字节基准。

`caseNN.json` 的 `body.time.ns` 记录同一进程串行墙钟纳秒。主立面通过 CPython 的函数进入、正常返回与异常退出事件观察，按原顺序保留每行 evaluate、其中的 adjust、每次 witness 和拒因。检查点照原调用，还核对调用数和先后次序。计时包含观察开销和抢占。摘要计算在计时外，输出不含像素和几何参数。

`body.stats.measured_ms` 按窗汇总。generation 包含 accumulate 和 hypotheses，后者包含 transitions、triples、boundary 与生成阶段的 outline。fit 包含 adjust 和 other_fit。combine 是主立面调用开始至进入合并的时间，after_join 含分区与 adjudicate，witness 已计入 adjudicate。各层有包含关系，不能相加。个别窗若未到合并，combine 和 after_join 留空。

## 推演

`body.stats.modeled_gain_ms` 是 24 窗逐窗计算的节省，`final_ok_gain_ms` 单列最终通过窗。正数表示缩短，slower 统计变慢窗数。每窗的原始推演在 `body.projection`。单位为纳秒。

* 假定三个分支同时出发。设合并前耗时为 C，合并后为 P，两辅助分支耗时为 R 和 L，基线为 `max(L, max(C, R) + P)`。未到合并时取主立面全程为 C，P 为零。lid 尚未返回不阻挡见证，最终仍须收齐。
* 将 C 减去各行 evaluate 用时作为统一就绪点，保守地把其余开销全留在前端。所有行须等排序去重完成。fifo 在主进程和已结束原任务的辅助进程之间按就绪顺序派发下一整行，同刻按主、rim、lid 排序。派发无需预知行耗时，返回结果按原行号归并。fifo_1ms 额外给每次辅助派发计 1 ms，用于估计通信敏感性。
* optimum 枚举所有整行三路分配，允许事后知道各行代价、不同进程的行乱序开工，执行器内保持原顺序。这个理想上界不能直接用于在线调度。若该项中位数仍低于 40 ms，可停止以节省中位 40 ms 为目标的整行分工尝试。
* `*_2x` 单独将对应部分耗时减半，`*_ceiling` 单独令其耗时为零。generation 与 fits 对应生成和拟合，both 同时改变这两项。所有推演均保留其余代价及等待，每项独立计算。

模型未实测进程通信、辅助进程准备列数据、并行资源竞争、抢占与撤销。这里不声称实板帧率、端到端恢复加速或精度。

## E97 开发快照的结果

2026-12-30 用 `primary_a` 实测，27 个原决定一致。有 24 组进入候选生成，主立面没有可拟合行的有 9 组，1 行和 3 行各 1 组，10 行有 13 组。严格要求双立面的旧策略只有 2 组最后通过，另外 25 组仍在总分母里。这个入口用于定位中断恢复耗时，不能取代实际的静态单次方案。工作集峰值 144.32 MiB，Job 提交峰值 155.87 MiB。汇总 SHA-256 为 `544c63a5ade3d3b062e9ece81a58fb92538d2b63469233a7511bd9f5d778a2d3`。

| 原生单进程串行段 | 主立面总计 | 候选生成 | 行拟合 | 其中角点调整 | 补充立面 | 顶面 |
|---|---:|---:|---:|---:|---:|---:|
| 24 组墙钟中位 ms | 201.30 | 127.49 | 109.91 | 108.33 | 169.27 | 161.91 |

每列分别取中位，且存在包含关系。按三分支同时启动推演，基准中位为 350.82 ms。

| 假设 | 24 组节省中位 ms | 节省至少 40 ms | 最终通过的 2 组节省中位 ms |
|---|---:|---:|---:|
| 预知每行耗时并最优分工 | 0 | 10 | 143.00 |
| 顺序派发，每次辅助通信 1 ms | 0 | 10 | 134.67 |
| 生成减半 | 7.83 | 11 | 99.61 |
| 生成与拟合都减半 | 7.83 | 11 | 184.45 |

不能从 2 组推断实板收益。也不能把 9 次无候选视作提速。对比[现有 E99 断流时间表](../reacquire_window/observed.csv)，同一次测量保持两个辅助分支时长不变，整个并行区间减去较慢的辅助分支，8 次差值中位只有 19.29 ms。下一步优先考虑与两个辅助分支都无关的串行开销。
