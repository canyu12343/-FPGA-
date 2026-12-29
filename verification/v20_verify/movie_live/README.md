# 用连续 RTL 分片验证自动请求和撤回

只接受 [movie_reader](../movie/movie_reader.py) 封存的合成电影。从 SHARD 0 开始，分片按序连接，共用一个 [requested.Session](../../../software/host_pc/geometry_v11/v20/requested/__init__.py)。不运行仿真器，不开网口，不读取轨迹或尺寸标签。复用 [History](../analytic_walk/walk.py) 的内存交付逻辑，保持工作站的自动请求、当前帧复核、跟踪和撤销条件。

在仓库根目录运行。将变量换成制作时打印的完整 SHA-256。每次用新的输出名。

~~~powershell
$dir = "verification/v20_verify/movie_live"
python -B -X utf8 "$dir/test_bridge.py" -v
python -B -X utf8 "$dir/test_packed_replay.py" -v
python -B -X utf8 "$dir/test_pipeline.py" -v
python -B -X utf8 "$dir/test_audit_playback.py" -v
python -B -X utf8 "$dir/bridge.py" movie_a $initial live_first $shard0
python -B -X utf8 "$dir/bridge.py" movie_a $initial live_next $shard0 $shard1 --previous live_first $firstLive
~~~

`$firstLive` 取上一步 `LIVE` 行最后一个值。增加分片时，`--previous` 校验旧分片、版本及原有逐帧选择记录。后台耗时与显示许可可能受负载影响。仅当从 0 到 27 的所有分片按序给齐并追加 `--ready $ready` 核验完整 605 帧回执，报告才会标为全片。

先耗尽公开读取器，校验两眼、槽位、标定、连续序号和 CRC。回放逐帧复查 SHA-256，按 OSH4 真实位布局编解码 LIVE。自动请求发生在 n 时，保留 n+4 至 n+11 的八对原始完整图，再用 n+12 至 n+14 的 LIVE 独立核验。只在收到 n+94 后交付历史。即使第 11 帧才移动也要执行原有否决。片尾未到交付时刻则保留未完成记录。

结果写入 `.sim_out/v20/in_motion/<输出名>/live.json`。先看 `hands_free.session.events`、`delivered` 和 `audit`，再看逐帧 `decisions` 与 `joint_permitted`。只有实际获准的姿态才在 `first_permitted_samples` 中记录一次历史读数。单独的 `joint_accepted` 不能证明当前帧获准。诊断设定同箱和同支撑面，未验证实体身份或精度。每 11 帧重置一次 RTL，回放使用虚拟时钟描述符，不能据此推断实机帧率、网传、屏幕显示或硬件连续运行。

## 可选的加速回放

默认模式在每一帧的计时内执行完整 LIVE 打包、解包和逐平面核对，回执的 `decoder` 为 `reference_live_roundtrip_v1`。加上 `--packed` 后，回执的 `decoder` 为 `audited_native_projection_v1`。每种模式各自从第一片建立回执链。

~~~powershell
python -B -X utf8 "$dir/bridge.py" movie_a $initial fast_first $shard0 --packed
python -B -X utf8 "$dir/bridge.py" movie_a $initial fast_next $shard0 $shard1 --packed --previous fast_first $firstFast
~~~

`$firstFast` 取 `fast_first` 输出的完整 SHA-256。加速回放与默认模式共用公开读取器、原始预检和会话。预检后，[packed_replay.py](packed_replay.py) 在开始计时前额外顺序读取一遍，逐帧用原解码器核对 LIVE CRC、真实传输位和往返结果，再逐个比对原生数据直接生成的视差、置信标志、可信掩码和预览。只保留已核验的描述符引用。额外一遍的帧数和耗时分别见 `reference_roundtrips` 和 `reference_roundtrip_s`，两者均计入运行成本，后者不计入 `playback.total_s`。

正式回放重新读取当前帧，核验原始 SHA-256 和 CRC，重算本帧的四个 LIVE 平面及像素统计。默认和 `--packed` 两种模式都没有预取队列，共用帧时钟、截止时间和请求逻辑，仅在会话请求的八个位置解码 STILL。核验失败直接中止，不切换解码模式。对照时请保持分片、机器负载和进程优先级一致，分别比较预检开销、计时内到达间隔、逾期数和实际授权。

`--previous` 会在预检前拒绝缺少模式标记、模式不一致、源码哈希不一致或旧时间线缺失的回执。加速模式额外绑定 `packed_replay.py` 的哈希。校验还要求旧分片是本次输入的严格前缀，回放后核对已有时序。切换模式或修改所绑定的代码时，请用新的输出名从首片开始。Python 调用 `bridge.replay(suite, initial, shards, ready=None, previous=None, packed=True)` 可直接取得同一诊断字典，不创建输出目录。

## 最多提前准备一帧

`--pipeline` 单独使用，已包含加速回放的完整预检和 LIVE 往返核验，不能与 `--packed` 同传。回执的 `decoder` 为 `one_ahead_native_projection_v1`，同时绑定 `packed_replay.py` 和 [pipeline.py](pipeline.py)。Python 调用使用 `pipeline=True`。

~~~powershell
python -B -X utf8 "$dir/bridge.py" movie_a $initial pipe_first $shard0 --pipeline
python -B -X utf8 "$dir/bridge.py" movie_a $initial pipe_next $shard0 $shard1 $shard2 --pipeline --previous pipe_first $firstPipe
~~~

`$firstPipe` 取 `pipe_first` 的完整回执哈希。独立读取线程每次重读一帧、复查 SHA-256 和原生 CRC，仅准备 LIVE。主线程取走当前帧后，读取线程才可启动下一帧。已完成但尚未取走的任务仍占用唯一位置。

主线程按原顺序调用会话。只有自动请求对应的八张原始帧进入历史工作线程，依次解码 STILL 并重算同帧 LIVE CRC。第 n+94 帧完成判定时，八个核验必须全部完成才能交付。若回放提前结束，仍检查已提交的核验，保留未完成状态。源字节变化、同帧核验失败、取帧排队达到 120 ms 或交付时核验未完成都会中止。

## 帧号和实际用时

名义频率约 41.6226 Hz，周期 T 约 24.0254 ms。默认及 `--packed` 以首张实际到达为基准。`--pipeline` 在首次提交读取之前确定独立时钟起点，第 k 帧从 1 算起，计划到达为起点加 kT，判定截止为起点加 (k+1)T。Windows 用进程内的高精度可等待定时器按 `perf_counter` 绝对目标唤醒，按实际时刻记账。任何一次迟到都不会顺延截止时间。

`playback.preparation_ms_p50_p95_max` 包含等待时钟的时间。单独检查流水线的读盘、SHA 和解码可用 `playback.pipeline.preparation_ms`。主线程判定耗时从实际到达算起，包含排队。按原会话获准的编号见 `permitted`、`joint_permitted`，再看 `playback.permitted_by_deadline` 和 `playback.joint_by_deadline`，两者还要满足到期限制。后两项仅用于诊断，不模拟丢帧，也不改变前两项授权。

- n+94 完成本帧检查之后才交付历史，故最早在 n+95 获准新解。若中途撤销，原来八对静止的记录依然可以存在，失效姿态不能重新显示。检查 `retired` 和 `hands_free.solved_after_end`。
- `--previous` 核对旧分片、源码与已发生的选择及姿态。调度会影响实际许可与耗时，不能要求异步回调完全同一时刻。代码变动后另开新链。先以 594 帧为前缀，给满片补上第 28 片的 11 帧和整片 READY。
- [离线评分](../in_motion/judge.py)使用独立预测封签。逐停五项几何过线、全程跟踪、现在是否可显示、是否赶上时限必须分开统计。仅凭同一时间线不能把离线解的尺寸成绩归给在线会话。

## 首次同输入对照

前三个封签分片总计 66 帧。标准解码与 `--packed` 的 timeline、decisions、hands_free、retired 和交付结果逐项一致。第 35 帧申请，第 129 帧才可能封存，当前长度不够，两边都没有授权。该长度足以检查发起逻辑，没有证明完整建模。

单进程计时中，两次解码完成的平均到达速率分别为 17.73、35.89 帧/秒。加速版准备耗时中位 21.03 ms，判定中位 4.44 ms、P95 为 23.25 ms。以首帧为原点累计，66 帧中有 59 帧没有赶上固定期限，故不能据此宣称 720p 实时。此次对照串行读取，每次都校验输入，仅用于定位代价。

## 只读核算已有回执

[audit_playback.py](audit_playback.py) 只打开本机 `.sim_out/v20/in_motion/<输出名>/live.json`，以回放输出 `LIVE` 行上的完整 SHA-256 校验文件，要求合成、非盲、非实机诊断标记。它不打开电影、运行模型或创建新回执。它核算已存时序和许可记录的一致性，不重新验证源电影和历史版本。将下面的 `$pipeSeal` 换成原始回放输出的哈希。

~~~powershell
$dir = "verification/v20_verify/movie_live"
$audit = python -B -X utf8 "$dir/audit_playback.py" pipe66 $pipeSeal --frames | ConvertFrom-Json
$audit.counts
$audit.through_decision_hz
$audit.windows
$audit.frames | Where-Object late_at | Format-Table seq,late_at,arrival_lag_ms,queue_ms,service_ms,slack_ms,reason
~~~

不加 `--frames` 时仍报告逾期帧号及余量最小的五帧。每帧余量为 T 减到达相对计划的延迟，再减从实际到达到判定结束的耗时。准备可以与上帧判定并行，不重复扣除。逾期帧按首次越过截止时间的环节归入到达、取帧排队或取走后处理。串行回执没有独立排队记录，到达后的超时统一归入 `post_arrival`。该分类只能确定越界环节，不能从汇总记录反推某个内部函数的耗时。

| 核算字段 | 口径 |
| --- | --- |
| `interarrival_hz` | 首末帧实际到达之间的间隔数除以间隔总时长 |
| `source_hz` | 流水线从独立时钟起点到末帧实际到达的总帧数每秒 |
| `through_decision_hz` | 流水线各层计数统一除以从独立时钟起点到末帧判定结束的秒数 |
| `wall_hz` | 各层计数统一除以原回执 `playback.total_s`，从首帧开始读到回放停止，排除预检及额外离线核验 |
| `timely_decisions` | 截止时间内完成判定，含明确拒绝 |
| `timely_permits`、`timely_joint_permits` | 截止时间内真正获得当前模型许可、联合许可的帧数或相应吞吐 |
| `held_after_seal` | 交付之后请求仍有效的帧数，只是可供复验的机会，不能代替许可 |
| `unissued_lower_bounds` | 按请求间隔至少 101 帧估出的后续理论下界，不能保证产生请求或模型 |

### 66 帧流水线复核

`packed66` 和 `pipe66` 的输入绑定、逐帧选择、判定及交付记录一致。两次运行各自的时钟起点规则见上文。

| 观察项 | 串行 `packed66` | 流水线 `pipe66` |
| --- | ---: | ---: |
| 到达间隔折算（帧/秒） | 35.895 | 41.617 |
| 及时判定 | 7/66 | 65/66 |
| 到达时已错过一周期 | 57 | 0 |
| 到达后才逾期 | 2 | 1 |
| 第 39–46 帧判定中位耗时 | 23.221 ms | 5.944 ms |
| 及时模型许可 / 及时联合许可 | 0 / 0 | 0 / 0 |

流水线源到达率 41.609 帧/秒。从源起点算到末判定，判定总吞吐为 41.495 帧/秒，及时判定为 40.866 帧/秒。读取、SHA 与解码 P95 为 17.627 ms。所有帧都在计划到达前准备好。首帧是唯一逾期帧，到达迟 0.297 ms、排队 0.176 ms、取走后处理 24.242 ms，合计超出 0.689 ms。若排查首帧耗时，应分别记录线程首次启动和选择器首次运行的时间。

66 帧的判定原因均为 `no_current_measurement`。第 35 帧申请，39–46 帧留存，47–49 帧独立见证。第 50 帧因 `no_target` 撤销，早于第 129 帧计划交付和第 130 帧最早显示。延长到 132 帧可以核对首组历史交付，无法恢复已撤销的许可。后续验证应优先覆盖下一次交付以后仍在保持的时段。第二次请求最早在第 136 帧发起，第 231 帧才可能获准，至少需 11 片。第三次最早第 237 帧发起，第 332 帧才可能联合获准，至少需 16 片。这些长度只给出调度下界。
