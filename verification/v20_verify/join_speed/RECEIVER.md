# E99 接收端复用同一次建模的光学量

本页描述已接入的可选实现。[原型记录](README.md) 的完整距离图预计算版只用于早期对照。正式路径保留原始 `current.Refit` 和每次完整的 `current.Patches`，避免另写一套面支持率门限和采样策略。未改动 `joint/current.py` 或 v19 接口。

## 启用与核验

默认关闭。[启动脚本](../../v19_verify/station.ps1) 的 `-SharedRefit` 对应 `--shared-refit`，只在增强模式的实板或基准入口使用。实际工作站要求 E99、OSR3 和配对地面。启动时校验 `PG200_SHARED_REFIT`，未设置或为 `0` 沿用原版，`1` 开启，其他值拒绝。与 `-RimNative` 独立，不额外要求 DLL、编译、进程或预热。纯静态、无槽和逐帧跟踪不会激活它。启动参数只表明实验开关，实际使用看 `shared_refit` 和 `shared_refit_attempts`。

| 当前窗口 trace | 含义 |
|---|---|
| 无 `shared_refit` | 原路径，或未到达本地接收端 |
| `armed` | 已经完成原接收端模型构造，等待通过 `reviewed` 检查点。此时撤销会随初始模型一起丢弃凭据 |
| `aborted` | 凭据已被消耗，检查或选择中断。禁止重试 |
| `retained` | 原策略保留了初始采样 |
| `selected` | 原策略采用了重选后的跟踪器 |
| `shared_refit_attempts` | 正常返回时，本窗口完整执行的重选尝试次数。零次代表没有可省的重复构造 |

即使 `selected`，仍须完成原有 `Lock` 安装、运动和光照核验、第一票及后续逐帧挑战。记录性能时，应将撤销、保留原点、真正重选分开，并同时统计原来的 `slot_restore_ms` 和 `tracker_ms`。

## 防护和计算

[收到已复核模型](../../../software/host_pc/geometry_v11/v20/reentry/cold_slot.py) 后，仍先按原样核对原始帧签名、认证、地面、清区掩膜、运动和 prepared 证据，再本地构造一次 `current.Refit`。启用时 [arm](../../../software/host_pc/geometry_v11/v20/reentry/shared_refit/__init__.py) 只记初始模型的弱引用、来源标识、几何数值及平面和雅可比校验值，凭据不保存帧或派生缓存。检查点撤销不会留下跨窗口状态。

[repeatable.prospective](../../../software/host_pc/geometry_v11/v20/reentry/repeatable.py) 在选择前消耗凭据，独立核对原始来源及认证状态。正常值、数值拒测、异常、撤销均没有第二次机会。选择分支和否决仍在同一份原策略中。每个子掩膜先保证没有新增观测，再让 [Variants](../../../software/host_pc/geometry_v11/v20/reentry/shared_refit/variants.py) 调用原始 `current.Patches`，重新处理全部面、距离图、分母、600 点上限、表面支持及顺序。共享的是固定物体的光度签名、双眼线段、光学雅可比和固定几何。若支持的面或任一有序地址改变，仍以原 `patch.predict` 检查全部 18 个扰动和深度导数。即使地址完全相同，也保留独立的跟踪器对象以维持 `paired_probes` 的语义。

## 单进程合成对照

```powershell
python -s -B -X utf8 verification/v20_verify/join_speed/test_receiver.py -v --timing
```

[test_receiver.py](test_receiver.py) 由合成双目平面在 `Prepare.consume` 边界提供观测，直接调用接收端 `_restore`、原 `acquire.Confirm` 和 `Confirm.challenge`。未创建工作进程、启动设备、读实拍图或调用 PDS。每次采样按同一几何交替运行，计时从接收端重建开始，包含新增校验和跟踪器构造。三轮中位数分别统计，线程周期有助于识别低优先级调度的影响。

该脚本自行轮换未设开关、显式关闭、显式开启，结束时恢复原环境。外部测量程序可分别设置 `$env:PG200_SHARED_REFIT='0'` 和 `$env:PG200_SHARED_REFIT='1'`，对同一已授权开发组执行相同的 E99 冷启动槽命令。两次必须保持并行、原生补充立面等其他选项相同。

## 本机局部对照

在 NumPy 1.26.4、OpenCV 4.10.0、单核环境完成 [5 项测试](test_receiver.py)。包括主动撤销、损坏凭据、重复使用、遮挡、近处 Q6、切换归属、随机掩膜。对照保留原始字段，只去掉两个新增的过程记录。工作集峰值约 93.3 MiB。下表为同一合成输入交替顺序各测 3 次的中位数，单位毫秒。

| 场景 | 原版 | 启用共享 | 用时变化 |
|---|---:|---:|---:|
| 纹理 | 111.32 | 72.00 | −35.3% |
| 分离区域 | 187.93 | 119.03 | −36.7% |
| 密集 | 60.69 | 39.87 | −34.3% |
| 保留原候选 | 54.63 | 55.45 | +1.5% |

上述时间仅涵盖接收端局部复核。保留原候选时几乎没有节约。要证明重新建模更快，仍需用同一断帧序列报告从第一张新帧到重新发布正确模型的时延，以及最差十秒显示率、模型率和误发布次数。

```powershell
python -s -B -X utf8 verification/v20_verify/join_speed/test_receiver.py -v --timing
```
