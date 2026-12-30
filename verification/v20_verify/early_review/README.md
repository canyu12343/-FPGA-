# 单次独立复核接收端

[EarlyBook](../../../software/host_pc/geometry_v11/v20/early_review/__init__.py) 供本机合成诊断选择。它沿用 `CaptureBook` 的校准、会话头、静止窗口、锁、终止和释放逻辑。调用者提供有限差分求解器，接口为 `prepare(first, cam)` 和 `freeze(visits, confirmed=True, same_support=True)`。接收端不发请求，也不改变首帧、交付、当前帧和跟踪许可。

## 在首次 LIVE 之前接入

以下示例在 `Timed` 初始化完成、尚未回放时使用。保留现有选择器和求解器。请在记录代码版本之前导入新包，若启用原生读取器，还要提前导入 `geometry_v11.v20.trackproof.packed` 并绑定其 `SOURCE`。

```python
from geometry_v11.v20.early_review import EarlyBook

s = driver.session
old = s.actor
if s.log or old.windows or old.visits or s.count or s.armed or s.future:
    raise ValueError("already_started")
book = EarlyBook(s.profile, s.camera, old.header["source"], old.header["grid_sha"],
                 engine=driver.engine, packed=False, parallel_identity=False)
if book.header != old.header:
    raise ValueError("different_binding")
s.actor = book
s.fast_still, s.packed, s.rebin = True, book.packed, False
try:
    result = driver.replay()
    result["receiver"] = book.timings()
    # Compare book.outcome with the separately sealed reference here.
finally:
    # replay() joins the workers. A truncated prefix may still own images.
    book.cut("closed")
```

`parallel_identity` 记录外部求解器实际采用的方式，不会启动线程。仅当外部求解器并行执行身份检查时才设置为 `True`。`packed` 仅影响历史包入场，与电影 LIVE 投影的加速开关无关。默认使用现有 Python 入场路径。显式传 `packed=True` 时，构造函数经原有 `connect()` 校验预先构建的 read7。缺失或校验失败直接报错，帧处理期间不编译。原生模式的生产验收还应独立记录源码、库和标签的摘要。

## 判定和时间

- `trackproof.bind` 逐停校验 8 对原始图与 11 条 LIVE 的关联、时间、历史回执、CRC 和跨停重复。后续 `_reference` 复查发送方提供的两份 CRC 清单。移动停也要保留进入记录，禁止把它的位置重新分给别的姿态。
- 每停构造一个 `review_once.Original`。联合时必须重新匹配相机、模型、原始的只读字节存储、数组对象和地址。匹配失败按现有 `review_once` 重算，所有 shape、linked 和独立否决保留。传给求解器的只有三个准备结果。冻结后先释放准备结果，再复核保留的九张 LIVE 的 Q6 和置信标志。结果只在本次会话内缓存，返回深拷贝。撤销后拒绝复用。
- `timings().visits` 的稳定停按 `bind_ms + verify_ms + prepare_ms + independent_ms + finalize_ms` 分解 `total_ms`。移动停没有准备和独立复核项。`admission_ms` 和 `fit_ms` 是原有接口的重叠统计，不能再累加。交付时间 `released_s` 取自回执，与本机 `History` 同钟时，`start_s - released_s` 给出交付到进入接收端的等待。
- `timings().joint` 依次记录 `freeze_ms`、`retire_ms`、`review_ms`、`finalize_ms`。各段绝对时刻使用 `perf_counter`，与同一进程的 `Angles._run` 同钟。缺少三停或运动停导致无法冻结时，`joint` 为空。工作线程中止后查询 `abort`。接收端结束之后还有 `Check.build`、收割、当前帧检查和运动许可。在线结果以实际 `playback.joint_by_deadline` 为准。
- 同步对照应逐项比较 `accepted`、`reason`、`legacy_ok`、`continuity`、`seeds`、`views` 和完整 `detail`，核对计划摘要及三停帧身份。每次分别复算 `series_sha`。复核器名称、可选模式和时间戳会影响运行证据摘要，不能把不同运行的 `series_sha` 当成几何摘要。

## 小型单测

从仓库根目录执行。只构造 4×4 数组，临时替换单测中的尺寸和光学探针。保留真实的帧绑定、闭锁、CRC、眼图签名、计划封签和新旧两路复核。原生库仅测试分派和拒绝，单测不访问编译产物、电影或传感器。

```powershell
$env:OPENBLAS_NUM_THREADS = "1"
$env:OMP_NUM_THREADS = "1"
$env:MKL_NUM_THREADS = "1"
$env:OPENCV_FOR_THREADS_NUM = "1"
python -B -X utf8 verification/v20_verify/early_review/test_early.py -v
```
