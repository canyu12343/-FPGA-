# 复核单槽回放何时重新跟上

本工具只核对既有的合成开发回执，保留 [原验收](../early_review/completions.py) 的时间和通过条件。没有网口、浏览器或现场帧率结论。旧版 `compact_run2` 的第 550–605 帧连续超时发生在引入几何子进程之前。

## 使用

在 Win64 工程根目录下用 cmd.exe。首行只使用人工构造的标量时钟。后两行分别用于已发表的旧回执、已核准的新隔离回执。第三行的两个变量由操作者提供，须使用封存文件的原始字节和对应 SHA-256，不能先解析再转写。两种回执入口均先启用 [window_cost 的进程限制](../window_cost/bounded.py)，不调用图像加载器。

```bat
python -B -S -X utf8 verification\v20_verify\resume_budget\test_resume.py -v
python -B -S -X utf8 verification\v20_verify\resume_budget\resume.py --published
python -B -S -X utf8 verification\v20_verify\resume_budget\resume.py --isolated-stdin %LIVE_SHA256% < "%LIVE_JSON%"
```

合成单测为三条轨迹各构造连续 56 帧超时。第一条交接持续超预算，第二条读帧接替了已恢复的交接，第三条仅异步跟踪超时。另有单次过载后恢复、部分覆盖、边界、乱序和独立接收时钟反例。单测的时间单位取 1/1024 秒，便于精确覆盖相等边界，不能代入原机性能。

## 本机复核结果

12 月 30 日，6 项人工时钟测试全部通过。按已公布的摘要读取旧版 605 帧合成数据，工作集峰值 20.83 MiB。510 帧及时，任意完整十秒最少 314 帧。在最长连续超时段（550～605）中，取走首帧时晚 0.160 ms，取走末帧时已晚 301.236 ms，最晚是第 588 帧的 387.038 ms。

55 次转换中，前帧交接超出节拍 254.381 ms，恢复余量 612.962 ms。没能与交接重叠的读取、调度交接、读前空隙、唤醒分别累计 431.679、214.344、13.591 和 0.043 ms。只有 1 次属于及时交接后单独跟踪超时。单看第 550 帧或给每帧加上完整读盘时间都会误判。

## 验证不同进程用不同物理核

在工程根目录用下列命令检查逻辑核拓扑和实际绑定。最后一条只创建一个极小的本机子进程，检查后还原。不会启动工作站和回放。

```powershell
$d = "verification/v20_verify/deadline"
python -B -S -X utf8 "$d/test_core_split.py" -v
python -B -S -X utf8 "$d/core_split.py"
python -B -X utf8 "$d/check_binding.py"
```

8 项分核测试通过。i5-12500H 的全核小测试将 2、3、6、7 号逻辑处理器交给几何进程，其余交给主进程，二者均为普通优先级。退出后复核 0～15 全部还原。实际按本次进程允许集合分配，不保证每次都分到这四个编号。

完整对照沿用[隔离模式](../geometry_lane/README.md)的输入和核验方式。两次分别使用未用过的标签。第二次给 `overlap.py` 再加 `--split-cores`，保持 `--isolate --compact --foreground` 和输入一致。结果的 `host.split_cores` 应给出拓扑、启动确认、回放前后核验及退出恢复记录。不能把上述小测试当成帧率改善。

## 解释

[Pipeline.drive](../movie_live/pipeline.py) 在取走前一帧之后才提交下一帧。单槽回放的上一帧交接、当前帧读取可以重叠。设上一帧取走距到期时刻为 L，取走至交接为 H，两帧计划时刻之差为 P。当前帧取走相对计划时刻的偏移满足

```text
L' = L + post_over - repaid + start_gap + read + wake + dispatch
post_over = max(H-P, 0)
repaid = min(L, max(P-H, 0))
```

将当前计划时刻和上一帧交接时刻的较晚者当作起点。其后到本帧实际取走，依次切分为等待读取开始、读取至准备完成、准备完成后等待到达、到达与前帧交接均已完成后等待取走。只统计起点之后的部分。读帧开始时间已经晚于计划，也可能被较慢的上一帧交接完全覆盖。`start_gap` 包含提交和线程调度，`read` 包含临时文件、散列、解压、解码及中途调度。仅凭这些墙钟不能归因于磁盘、CPU 或 GIL。

- `spans` 分全程、第三停交齐后至撤销前、交齐后至片尾和其中最长连续超时段。每段从首帧的真实取走偏移算到末帧取走偏移，共 N−1 次变化。末帧的交接仍计入验收。先看 `first`、`peak_pickup` 和 `last`，再看 `transitions_ms` 的逐项合计。每项最大值记为 `[当前帧号, 毫秒]`，其中 `post_over` 指前一帧的交接超额。
- `observer_ms` 用 [Session._take](../../../software/host_pc/geometry_v11/v20/requested/__init__.py) 已有计时。第三停封窗后含提交跟踪和姿态检查。`other_to_decision_ms` 为从取走到决策的其余部分。`after_decision_ms` 为决策之后到交接。三项和为 `handoff_ms`，与 `track_from_take_ms` 可以重叠。
- `previous_track_pending` 是取走当前帧时上一帧跟踪尚未完成的次数。`largest_track_overlap_ms` 统计上一次跟踪尾部与当前帧的重叠。`largest_track_tail_ms` 从取走与前帧跟踪结束的较晚者算到本次跟踪完成。它们包含排队及调度，不加进取走偏移。

对照时先核对 `acceptance` 和相同的几何计划、请求与撤销帧号。若 `read` 持续抵消 `repaid`，重点查回放源的解压和调度。若 `post_over` 持续增加，查看对应前帧的姿态与其余决策时钟。若仅 `track_only` 高，查跟踪积压。独立接收端可能早于前一帧取走就开始下一帧，不能套用单槽模型。此工具不推算取消读取开销后的帧率，也不重分配展示许可。
