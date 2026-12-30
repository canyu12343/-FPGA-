# E99 补充立面可选加速

默认关闭。只在已经启用 `--parallel-cold` 的 E99 工作站中，把当前八帧的额外立面提名交给独立的 OSR3-rim 进程。箱顶、主立面、原帧见证、竞争否决、地面及两半复核、后续跟踪不变。串行入口不读取此开关。

## 离线构建与检查

从仓库根运行。需要本机原有的 Win64 MinGW、VGA 投影库、列扫描库和 `cold_math` 库。已登记的旧库及摘要保持原样。先做不写入部署目录的检查，再显式构建。

```powershell
python -s -B -X utf8 verification/v20_verify/rim_native/test_native.py -v
if ($LASTEXITCODE -ne 0) { throw 'rim isolation checks failed' }
python -s -B -X utf8 software/host_pc/geometry_v11/v20/reentry/rim_native/binding.py
if ($LASTEXITCODE -ne 0) { throw 'rim build failed' }
python -s -B -X utf8 verification/v20_verify/rim_native/test_native.py -v --installed
if ($LASTEXITCODE -ne 0) { throw 'rim installed checks failed' }
```

第一条在测试目录临时编译，退出时卸载和清理。第二条打印 `BUILT <文件名> <SHA-256>`，在 `.sim_out/v20/rim_native/` 放置独立的 DLL 及同名摘要。第三条只读取已登记的库，检查输出的 `CHECKED` 文件名和摘要是否一致。加 `--timing` 可看合成输入的交替计时。测试是单逻辑核、单计算线程、低优先级，整个 Windows Job 提交上限 171 MiB。没有相机输入或真实并行采集。

## 启动、预热和回退

已装好上面的库、已连接真实 E99 双目并确认网口后，按目标二选一。第一条打开工作站，第二条独立测 60 秒。不要并用两个接收端。两条命令都不写板。

```powershell
.\verification\v19_verify\station.ps1 -Enhanced -ParallelCold -RimNative
.\verification\v19_verify\station.ps1 -Enhanced -ParallelCold -RimNative -Bench -Seconds 60
```

`-RimNative` 只给子进程传递开关。建议使用没有手动设置 `PG200_RIM_NATIVE` 的新终端。若要回退，在该终端移除手动设置的环境变量并去掉 `-RimNative`。现场不要边接收边编译。

1. 父进程先检查本版源文件对应的 DLL 与摘要。只有 rim 子进程加载它，核对原有库和入口，再把同一文件名和摘要送回。两个子进程均通过握手后，父进程向标准错误流写 `PG200_RIM_NATIVE_READY <文件名> <SHA-256>`，不会混入标准输出的 JSON。也可以检查 `slot._helpers.channel.rim_identity`。默认值是 `None`。
2. 启动握手只证明已加载。等第一组合法新窗真正走完补充立面提名，确认该窗的 `trace["rim_native_sha256"]` 与启动摘要一致，且 `trace["parallel_rim_native_ms"]` 存在。后者是本次 `parallel_rim_ms` 的同一个读数，不能相加。已计算但被数值条件拒绝的窗口也可能有该项。原始 `nomination_backend=native` 只说明基础数学库已启用。若要排除预热，把这组单列，从后续独立新窗开始计时。
3. 开关取值只有 0 或 1，未设置等同 0。显式开启遇到库缺失、校验不符、前置库缺失或握手不符时停止启动。不要替换摘要或用旧库冒充当前构建。回退时退出工作站，将 `$env:PG200_RIM_NATIVE = '0'`，按原命令重新启动。无需改动任何已安装的文件。

## 同一输入的离线对照

2026-12-30 用 E97 开发组与空场回放同一批 27 个窗口，24 个进入耗时对照。逐窗核对候选、顺序、原始浮点值与撤销点，24/24 一致。其余三窗也核对原先的退出分支，未纳入加速统计。

| 观察量 | 结果 |
| --- | --- |
| 额外立面搜索耗时中位数 | 194.20 → 164.51 ms，两个中位数相差 15.29% |
| 每窗分别算节省比例后取中位数 | 26.30%，18 窗变快，6 窗变慢 |
| 实验进程峰值工作集 / 作业提交量 | 144.81 / 155.62 MiB |

命令为 `python -s -B -X utf8 verification/v20_verify/rim_native/replay.py product_a`。重放换新标签，不能覆盖已封存的目录。原回执 `.sim_out/v20/recovery_match/product_a/comparison.json` 的 SHA-256 为 `d6adffc6739f2b4369fee7bd54427576aaa0f25a6378fb05867f263fac7d212b`。本机 DLL 为 `rim_73061316f0d9038f470a2280.dll`，SHA-256 为 `dcfa37b81a0acba5cc45676e2b0e0c74faa244071f48a746ffdb2a20eb8a10c6`。构建产物仅在本机保留。

此处测的是单项提名。并行工作站取多个分支中的最迟完成时间，再做复核。若主立面耗时更长，额外立面早完成对恢复总时长可能没有影响。还需要 E99 真机对照缺帧后恢复和全链路帧率。

调用者保留当前窗原有来源、CRC、连续性、只读保护和撤销。在单独的验证进程中加载一次，再交替比较。下面的 `chart` 是原始 `native.Chart`，`inputs` 为同一组 `(*ev.observed, *ev.eyes)`，`kernels` 沿用已有 `cold_math.load()`。

```python
from geometry_v11.v20.reentry import parallel_nomination as pn, rim_native

worker = rim_native.load()  # 在计时外执行一次
args = "rim", chart, inputs, kernels, True, checkpoint
old = pn._compute(*args)
new = pn._compute(*args, rim=worker)
```

比较所有有序候选、几何值、空结果、检查点顺序和数值拒因。不要把两次计算合并成两份证据。真实恢复性能仍要独立统计从缺帧后第一张完整输入到再次确认的时长。

## 产品与前期实验的区别

[产品包](../../../software/host_pc/geometry_v11/v20/reentry/rim_native/)在全部原生点投票后，利用 20 行保护带缩短纵向滤波。保留全部平移和双眼投影，按 51 个样本的符号与截断幅值计算列响应。七个角度共享算术，保留逐行点积、原条带内核和角度顺序。35 点法线网格仍交给 OpenCV 做双线性插值。所有结果只属于当前窗口。

产品继续调用原 `cold_groups.triples`、`track_seed.fit_rows` 和 `bootstrap.evaluate`。前期实验中的额外 19 角度分组拟合、调整时的光学线提取和 7×7 量化取点替换均未进入产品。这样保留封存依赖，且不需替换共享函数。前期 E97 的速度数字不能归到此版。

[单线程测试](test_native.py)覆盖未开启和错误开关、缺失或摘要错误、模拟父子握手、单进程内子任务收发、共享区清零、不同列范围、两种顶面可见性、噪声和反相、并列及临界角度、倾斜相机、四个撤销点、拒绝与完整候选的逐字节等价。真实跨进程握手和实拍恢复应由已授权的工作站另行验收。
