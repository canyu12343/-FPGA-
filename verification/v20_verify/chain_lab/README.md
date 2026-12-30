# E99 合成流的页面交接对照

本工具只用于定位主机和浏览器的传输、绘制停顿。所有画面按公式生成，不访问设备或样本相册。完整浏览器首轮因内存保护退出。下面的 15 秒记录只到客户端校验，屏幕实测以[实板日志](../../../docs/V20_LIVE_BOARD.md)为准。

## 12 月 30 日 · 先把接收到校验和屏幕绘制分开

使用 [单路 HTTP 校验端](transport.cjs)复用页面的包校验与当前模型检查。每次只运行一行。两次都没有生成时隙跳过。

~~~powershell
python -s -B -X utf8 verification/v20_verify/chain_lab/lab.py --run --verify-only --seconds 15 --eyes noisy
python -s -B -X utf8 verification/v20_verify/chain_lab/lab.py --run --verify-only --seconds 15 --eyes frozen
~~~

| 双眼输入 | 主机发布时有模型 | 客户端新曝光 | 客户端当前模型 | 最少十秒当前模型 | 从接收到校验 P50 / P95 | 进程组峰值 |
|---|---:|---:|---:|---:|---:|---:|
| 每眼独立加微弱噪声 | 630 | 632 | 632 | 419 | 18.786 / 37.473 ms | 257 MiB |
| 重复同一对灰度图 | 0 | 630 | 0 | 0 | 15.684 / 33.680 ms | 221 MiB |

每个阶段都按该阶段的事件时刻独立截取 15 秒。首尾有预热和收尾，跨界事件会使后级多计或少计，不能将 632 减 630 当成重复帧。冻结组保留变化的帧号、时标、Q6 探针和校验值，验证只收到新包不能证明有当前模型。两项都没有相机、物理网卡、浏览器画布或显示器，不能据此宣称全链路通过。校验脚本配套 [计数测试](test_meter.py) 和 [输入测试](test_local.py)。

## 启动

使用工作站原有的 Win64 Python、NumPy、OpenCV、Node、Playwright 与已安装的 Edge。Node 须能解析 `playwright`，沿用已有 `NODE_PATH` 即可。OSR3、紧凑解码和 XYZ 校验所需的既有本机库及其摘要必须就绪。工具不编译、不下载。使用仓库根目录的 PowerShell，每次只运行一条。

```powershell
python -s -B -X utf8 verification/v20_verify/chain_lab/lab.py --run --seconds 15
python -s -B -X utf8 verification/v20_verify/chain_lab/lab.py --run --seconds 15 --relay watch
python -s -B -X utf8 verification/v20_verify/chain_lab/lab.py --run --seconds 15 --relay 1
python -s -B -X utf8 verification/v20_verify/chain_lab/lab.py --run --seconds 15 --relay watch --bounded
```

先运行 `python -s -B -X utf8 verification/v20_verify/chain_lab/test_local.py -v`，不启动浏览器。上面最后一条使用独立的短时限制。启动需物理可用大于 2432 MiB、提交余量大于 8192 MiB，两盘各余 20 GiB 以上。每 100 ms 检查，物理可用低至 1536 MiB 或提交余量低至 7168 MiB 即中止。子进程树提交上限 1152 MiB，窗口限 15 秒，另给启动和收尾 45 秒。以下为常规限制。

默认 `--relay 0`，另两种模式分别只记录交接机会、在允许后提前读。可加 `--slab` 单独对照固定三槽，浏览器不支持时停止。对比各臂请固定时长、槽选项、库版本、环境和前台负载，交替运行。不应将一次无提前请求的运行当作 relay 加速证据。

只从 [lab.py](lab.py) 进入。运行前可用物理内存须大于 2.5 GiB、系统提交余量大于 7 GiB。父进程每 200 ms 检查，运行中低至 1.7 GiB 或 6.5 GiB 即中止。时长允许 10 至 120 秒，整项截止为时长加 90 秒。子进程在被放进匿名 Windows Job 后才收启动配置，超限或异常关闭 Job 可回收本次测试进程树。Edge 只使用 Playwright 新开的临时无头配置，退出清理临时目录。不要连接用户浏览器。只看退出码为 0 的标准输出 JSON。不使用录屏、截图、持久化媒体或浏览器跟踪。

## 覆盖范围

* [generated.py](generated.py) 用 [exercise_chain.Fixture](../../v19_verify/exercise_chain.py) 生成静止立方体场景。一个基准包和一个全偏移样本先经独立 OSR3 接收器校验，正式测量换用新接收器。每个时隙根据序号重新选择 64 个探针各自的 0 或 4 个 Q6 单位扰动，更新真实打包的视差、对应 XYZ、序号、tick 和 CRC。探针相距超过 8 像素，轴向支持邻域互不相交。仅选择不改变证书峰值、有效计数和支持位的探针。逐帧核对实际送入的噪声模式互异。无长序列缓存。物体姿态和大部分深度保持不变。默认 frozen 将灰度固定，noisy 按各帧序号独立生成双眼 ±3 灰度级扰动，同时按原布局打包原图与校正图。
* [worker.py](worker.py) 走原 OSR3 解码、XYZ 绑定、Stream、注册跟踪、split_surface、Handoff 及 HTTP 分段写入。复用 [SimWeb](../../v19_verify/exercise_motion.py) 限本机、一次性随机令牌、禁用写操作。封装层只对外提供 `physical=false,simulated=true` 和 `origin=generated`，生产模块按原样运行。只在临时服务内存里适配来源判断并插入标量观测点，原文件不变，插入位置变更时立即失败。
* [edge.cjs](edge.cjs) 固定 1536×900、DPR 1，打开 `/?pipeline=1&lead=1&view=depth-xyz`。沿用 FramePacket、XYZSlots 两项完整 CRC 和槽位校验。实际调用 640×480 深度图的 putImageData 后核对 64 点 Q6 和 LUT 颜色。每次 rAF 核对来源、当前曝光、深度及点云投影标识，非空点数和年龄。只有首次观察到的有效曝光计数，断流后要求撤下。XYZ 画布实际像素尺寸在 `xyz_raster`，每行是页面时刻与宽高。期间只传递和保留标量。
* 接收泵使用内存批次，沿用 Fixture 的 15 ms 包内时间分布。没有真实 UDP、IOCP、网卡负载、收帧子进程 IPC 或物理相机。rAF 证明页面当时可观察到绘制标识，不能证明显示器已扫描像素。探针检查和标量记录也有运行开销。

## 如何读结果

[chain_score.py](chain_score.py) 以首尾各 8 个往返中的最短样本对齐页面与主机时间。先预热 1.5 秒，按预定时刻截取完整固定窗口，结束后再送 250 ms 并检查撤销。生成器超期跳过已过时隙，不补发。先看 `planned`、`skipped_slots`、`scheduler_ms`、`fast_track` 与 `clock`，分清输入抖动与页面损失。跨时钟短延时要结合 `half_rtt_ms` 和 `drift_ms` 判断。

* `stages` 按生成、接收、发布、选中、服务端写完、页面校验、绘制、rAF 首见分别去重统计。每项独立计算完整左闭右开滚动十秒窗，保留精确最差起始纳秒。生成和接收沿用同一个注入时刻，不能用这两列估算解码耗时。服务端写完不保证客户端收到。
* `stages.observed.min_count` 是页面最低十秒新画面。严格大于 40 Hz 需要 401 张。按这个窗同号核销 `same_worst_window`，其中 `never_observed` 在全场均未观察到，`outside` 在窗外出现。独立滑动的各段最低值不能直接相减。
* `observed_latency`、`worst_observed_latency` 只统计已观察到的帧。show 含 draw 和 space，各段有重叠。查看 `longest_gaps` 中超过两个时隙的断点及相邻编号，同时核查 `missing_raf`、`raf` 和全部运行期的 `transport_whole_run`。识别实际提前请求看 `relay.launched`，其可追踪子集见 `relay_samples` 和 `relay_us`。未观测的帧不填造绘制延时。
