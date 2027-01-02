# 同一组八帧的地面拟合对照

只测 E99 双立面路径的地面阶段。输入是按公式生成的三层 VGA Q6 和布尔掩膜，两个半窗分别拟合，整窗重新建表、拟合和否决。试验不读取实拍、标定文件或原始包，不生成图片，不启动工作站。

2027 年 1 月 3 日本机离线对照通过 8 项。每个半窗 9,600 点和 38,400 点时，四次配对节约时间的中位数分别为 4.125 ms 和 11.638 ms。前者单次节约约 1.37～9.13 ms，波动较大。进程工作集峰值 100.18 MiB，提交峰值 97.02 MiB。此结果不计入实际建模帧率，默认入口未改。

## 复现

在仓库根目录使用 Win64 Python。机器须已有通过源文件和摘要检查的 `optics.native` 与 `reentry.cold_math` DLL。测试不编译。第二条命令包含第一条的全部检查，需要计时时只运行第二条。

```powershell
python -s -B -X utf8 verification/v20_verify/floor_overlap/test_floor.py
python -s -B -X utf8 verification/v20_verify/floor_overlap/test_floor.py --timing
```

脚本在加载 NumPy 前沿用 `real_rim/memory_guard.py` 的进程 Job 和数学库单线程设置，并用 `deadline/core_split.py` 在继承的掩码内各取两个不同物理核的一个逻辑处理器。单进程、Idle、私有提交上限 240 MiB。启动和每次调用前检查可用物理内存大于 2.5 GiB、系统提交余量大于 7 GiB、亲和性和峰值，90 秒上限在检查点执行。功耗策略、核类型、同时运行的负载都可能影响墙钟。

同平面、半窗微差、半窗冲突、运动、单边票不足、另一边采样退化和整窗点数不足均有对照。三个阶段同时失败时检查原来的拒因优先级和线程回收。另查开关、资源回退、失效的 Sampler、输入不变和拒绝后解除引用。成功项逐字节比较 Chart 的全部字段、统计和去掉实验计时的原始 trace。拒绝项比较拒绝类型、原因和 trace。测试要求实际进入原生 tile_votes，除专门的回退用例外，未启动并行或未排空均失败。

## 如何判断收益

两个固定密度各预热一对，再按 AB、BA、AB、BA 做四对。A 直接调用 `ground.fit`，B 调用独立入口，包含创建线程、资源检查、等待和销毁。全窗有 9600 个掩膜点，两半分别各有 9600 或 38400 个点。每对输出原始毫秒值、差值和阶段记录。每组的 `median_paired_ms` 是四个 A 减 B 的中位数，正数表示节省。任一字节不一致或 B 回退即中止。只报告整个单进程至当时的累计工作集和提交峰值，无法由它们反推各分支单独的峰值。

若两组差值接近同组波动、交替顺序改变收益方向，或拒绝/峰值异常，应先保留原路径。合成结果无法直接换算成丢帧恢复毫秒数或模型帧率。若收益稳定，再做同窗开发输入对照和真实第八帧至第一票的时标核验。

## 接口与边界

原 [ground.py](../../../software/host_pc/geometry_v11/v20/reentry/ground.py) 参与 cold_math 签名，rim_native 也引用该签名。本试验保留原文件和两个 DLL 身份。独立入口为 [floor_overlap.fit](../../../software/host_pc/geometry_v11/v20/reentry/floor_overlap/__init__.py)，调用形式与原 `ground.fit(ev, cam, stable, numeric=provider)` 相同。测试自行管理进程内开关。当前设置 `PG200_FLOOR_OVERLAP=1` 不会改变工作站行为。

只有显式调用该入口、开关精确为 `1`、传入已校验原生库的 E99 `cold_math.tiles.Sampler`、运动通过且资源允许，才启用并行。调用者在整个调用期间独占原始证据，数值阶段只获得原有数组的只读视图。保留每次半窗拟合的独立 Sampler、固定 RNG、候选与残差顺序。一个临时线程拟合前半窗，调用线程先为全窗建表再拟合后半窗。两边完成后按前半窗、后半窗、整窗顺序消费结果，原有全窗求解和独立一致性复核仍在调用线程执行。实验中暂时独立保留的全窗运算受原件 SHA-256 和语句树对照双重约束。

在 `provider.trace["floor_overlap"]` 查看 `requested`、`active`、`reason`、`drained` 和 `wall_ms`。启用时还有 `first_ms`、`second_ms`、`table_ms`、`join_ms`、`prepare_ms`，进入全窗复核后还有 `finish_ms`。前半窗与调用线程时段重叠，不能相加。资源不足时恢复原串行调用，拒绝和异常不会改成通过。

若后续接入，可在 `cold_slot._solve` 传给 `acquire.cold` 的独立局部接口中仅替换 `ground` 指向，保留原 `line_light`、`fast_rim`、`fold`、`isolation` 与 `inspect_lid`。继续由原 `local.certify` 和实时双票负责认证。不要修改全局模块引用。正式重建 DLL 时可把全窗建表和复核抽回共同实现。
