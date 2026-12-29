# 用连续 RTL 分片验证自动请求和撤回

只接受 [movie_reader](../movie/movie_reader.py) 封存的合成电影。从 SHARD 0 开始，分片按序连接，共用一个 [requested.Session](../../../software/host_pc/geometry_v11/v20/requested/__init__.py)。不运行仿真器，不开网口，不读取轨迹或尺寸标签。复用 [History](../analytic_walk/walk.py) 的内存交付逻辑，保持工作站的自动请求、当前帧复核、跟踪和撤销条件。

在仓库根目录运行。将变量换成制作时打印的完整 SHA-256。每次用新的输出名。

~~~powershell
$dir = "verification/v20_verify/movie_live"
python -B -X utf8 "$dir/test_bridge.py" -v
python -B -X utf8 "$dir/test_packed_replay.py" -v
python -B -X utf8 "$dir/bridge.py" movie_a $initial live_first $shard0
python -B -X utf8 "$dir/bridge.py" movie_a $initial live_next $shard0 $shard1 --previous live_first $firstLive
~~~

`$firstLive` 取上一步 `LIVE` 行最后一个值。增加分片时，`--previous` 校验旧分片、版本及原有逐帧选择记录。后台耗时与显示许可可能受负载影响。仅当从 0 到 27 的所有分片按序给齐并追加 `--ready $ready` 核验完整 605 帧回执，报告才会标为全片。

先耗尽公开读取器，校验两眼、槽位、标定、连续序号和 CRC。回放逐帧复查 SHA-256，按 OSH4 真实位布局编解码 LIVE。自动请求发生在 n 时，保留 n+4 至 n+11 的八对原始完整图，再用 n+12 至 n+14 的 LIVE 独立核验。只在收到 n+94 后交付历史。即使第 11 帧才移动也要执行原有否决。片尾未到交付时刻则保留未完成记录。

结果写入 `.sim_out/v20/in_motion/<输出名>/live.json`。先看 `hands_free.session.events`、`delivered` 和 `audit`，再看逐帧 `decisions` 与 `joint_permitted`。只有实际获准的姿态才在 `first_permitted_samples` 中记录一次历史读数。单独的 `joint_accepted` 不能证明当前帧获准。诊断设定同箱和同支撑面，未验证实体身份或精度。每 11 帧重置一次 RTL，回放使用虚拟时钟描述符，不能据此推断实机帧率、网传、屏幕显示或硬件连续运行。

## 可选的加速回放

默认模式在每一帧的计时内执行完整 LIVE 打包、解包和逐平面核对，回执的 `decoder` 为 `reference_live_roundtrip_v1`。加上 `--packed` 后，回执的 `decoder` 为 `audited_native_projection_v1`。两种模式各自从第一片建立回执链。

~~~powershell
python -B -X utf8 "$dir/bridge.py" movie_a $initial fast_first $shard0 --packed
python -B -X utf8 "$dir/bridge.py" movie_a $initial fast_next $shard0 $shard1 --packed --previous fast_first $firstFast
~~~

`$firstFast` 取 `fast_first` 输出的完整 SHA-256。加速回放与默认模式共用公开读取器、原始预检和会话。预检后，[packed_replay.py](packed_replay.py) 在开始计时前额外顺序读取一遍，逐帧用原解码器核对 LIVE CRC、真实传输位和往返结果，再逐个比对原生数据直接生成的视差、置信标志、可信掩码和预览。只保留已核验的描述符引用。额外一遍的帧数和耗时分别见 `reference_roundtrips` 和 `reference_roundtrip_s`，两者均计入运行成本，后者不计入 `playback.total_s`。

正式回放重新读取当前帧，核验原始 SHA-256 和 CRC，重算本帧的四个 LIVE 平面及像素统计。没有预取队列。两种模式共用帧时钟、截止时间和请求逻辑，仅在会话请求的八个位置解码 STILL。核验失败直接中止，不切换解码模式。对照时请保持分片、机器负载和进程优先级一致，分别比较预检开销、计时内到达间隔、逾期数和实际授权。

`--previous` 会在预检前拒绝缺少模式标记、模式不一致、源码哈希不一致或旧时间线缺失的回执。加速模式额外绑定 `packed_replay.py` 的哈希。校验还要求旧分片是本次输入的严格前缀，回放后核对已有时序。切换模式或修改所绑定的代码时，请用新的输出名从首片开始。Python 调用 `bridge.replay(suite, initial, shards, ready=None, previous=None, packed=True)` 可直接取得同一诊断字典，不创建输出目录。

## 帧号和实际用时

默认速率只用于虚拟采集时钟，内存中每次解码会占用真实时间。新回放记录 `playback.interarrival_hz`、到达间隔、准备和判定耗时。首张解码完成后，每帧给一个固定名义周期。后续解码超时不能把后续截止时间向后推。按原会话获准的编号见 `permitted`、`joint_permitted`，再看 `playback.permitted_by_deadline` 和 `playback.joint_by_deadline`，两者还要满足这条时间限制。后两项是诊断统计，没有模拟丢帧，也不改变前两项授权。

- n+94 完成本帧检查之后才交付历史，故最早在 n+95 获准新解。若中途撤销，原来八对静止的记录依然可以存在，失效姿态不能重新显示。检查 `retired` 和 `hands_free.solved_after_end`。
- `--previous` 核对旧分片、源码与已发生的选择及姿态。调度会影响实际许可与耗时，不能要求异步回调完全同一时刻。代码变动后另开新链。先以 594 帧为前缀，给满片补上第 28 片的 11 帧和整片 READY。
- [离线评分](../in_motion/judge.py)使用独立预测封签。逐停五项几何过线、全程跟踪、现在是否可显示、是否赶上时限必须分开统计。仅凭同一时间线不能把离线解的尺寸成绩归给在线会话。

## 首次同输入对照

前三个封签分片总计 66 帧。标准解码与 `--packed` 的 timeline、decisions、hands_free、retired 和交付结果逐项一致。第 35 帧申请，第 129 帧才可能封存，当前长度不够，两边都没有授权。该长度足以检查发起逻辑，没有证明完整建模。

单进程计时中，两次解码完成的平均到达速率分别为 17.73、35.89 帧/秒。加速版准备耗时中位 21.03 ms，判定中位 4.44 ms、P95 为 23.25 ms。以首帧为原点累计，66 帧中有 59 帧没有赶上固定期限，故不能据此宣称 720p 实时。此次对照串行读取，每次都校验输入，仅用于定位代价。
