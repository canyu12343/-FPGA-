# 已定位箱体的连续三边测量

## 选择操作

在 Windows x64 上先运行 `python -s -B -X utf8 software/host_pc/geometry_v11/table_native.py`。当前构建脚本使用本机 MinGW-w64。DLL 缓存在本机，启动时核对摘要。已有的校正、接收和原生定位环境须先按[主链说明](../studio/V11_BOARD_AND_MEASUREMENT.md)准备。关闭其他接收器，然后运行 [OmniStereo.cmd metric](../../../software/launchers/Open_Metric_Station.cmd)。

| 需求 | 工作站操作 | 独立统计 |
|---|---|---|
| 不移动箱子，直接观测 | 保持实时页面，露出桌面及箱体多个面 | 每次完整求解均从原始输入开始，记录拒测 |
| 固定机位测一件快递 | 点击「采空桌」，再放一件箱体并点击「测当前包裹」 | 桌面、照明和左右背景必须稳定 |
| 只更新位置 | 从已确认的定格点「确认同箱，开始跟踪位置」 | 沿用先前的外形，不算新尺寸 |
| 每帧更新外形及位置 | 先按第二行操作，单姿态成功后在 30 秒内点「确认同箱，每帧重测三边」 | 在本帧两眼重新估计三边，保留空桌和首次定位的来源 |

连续重测需要单姿态初始解、有效空桌和可用的本机算子。双姿态合并的结果不能启动此项。空桌至多保留 3 分钟。开始时箱体仍须处于原位。更新后可以小幅移动。若帧序中断、配置变化、输入超时、轮廓或实测视差不再支持模型，则退出。相似物品被无缝替换时，算法无法证明身份，换箱须重新采集。

用[实测记录](../studio/V11_RULER.md)记录静止时的 15 秒区间。连续重测按整段收到的所有完整帧计数，即使中途失跟也不缩小分母。主动继承外形的跟踪模式无法生成尺寸记录。两种计数方式请单列。冷启动失败率、连续有效率、屏幕实际刷新率、测量误差是四项不同指标。

## 当前帧如何确定尺寸

1. [控制器](../../../software/host_pc/geometry_v11/follow.py)从校正双目和原始硬件 Q6 建立初始几何。每帧用同一箱体的参考边取得台面内的二维位移和偏航。丢失参考边立即停止。帧身份含硬件序号、时戳及整帧校验。
2. [六参数求解](../../../software/host_pc/geometry_v11/current_shape.py)以该位姿及零尺寸增量启动。初始外形只用于寻找轮廓及构造参数坐标系。两眼分别沿 13 像素灰度剖面拟合边缘，再联合求两项平移、偏航及三个自由边长。检查在画范围、可见性、条件数、残差与覆盖。没有足够的观测时不给三边。
3. [原生算子](../../../software/host_pc/geometry_v11/optical_table.cpp)加速光度积分和射线与箱体相交检验。结果还需本帧原始 Q6 在至少四个网格上支持。没有 PC 端补算视差。
4. [显示与记录](../../../software/host_pc/geometry_v11/dashboard.py)仅接受当前曝光对应的结果，超时可丢弃。刷新时对齐图像与几何。记录窗口使用接收时刻分组，已过期或未完成的结果不计入成功数。

## 当前证据和限制

[Move1](V11_MOTION.md) 是合成输入通过实际 RTL 的工程回放。8 个启动、48 个后续运动视角。41 个视角可完成定位和重测，7 个失跟。与较慢的逐帧求解器逐次相差小于 0.001 mm。剔除右图或可信 Q6 的各 41 个对照全部拒测。重放 3 遍只用于测时，仍只有 41 个不同的有效视角。参照同一批次的[尺寸比较](V11_BURST_AND_PROFILES.md)，重测没有带来更高的达标率。

| 同轮回放计时 | 中位 ms | P95 ms | 最大 ms |
|---|---:|---:|---:|
| 位姿初始化 | 5.40 | 6.79 | 8.36 |
| 原版重测含位姿 | 31.83 | 44.47 | 47.52 |
| 原生重测含位姿 | 12.19 | 15.54 | 19.05 |
| 仅原生重测 | 6.94 | 9.61 | 12.01 |

分位数在逐次计时上计算。两条路径共用当次位姿耗时。中位耗时缩短约 62%，未包括网络、调度和浏览器。剖面单测对照了 5,120 条随机输入和 23 种深度姿态。在一次浏览器回放中，105 次后台更新呈现了其中 103 次，未观察到图像和外形错配。另用 30 Hz 的重复合成曝光跑两个 15 秒窗口。固定场景完成 450/450，在第 6 秒破坏双目支持后为 180/450。这些重复输入用于检验停止和统计逻辑，无法证明在真实运动、远距或低纹理条件下的精度和吞吐。

## 本机复核

下列命令需要本机已有的 Move1 回放、原始参考实现以及 Node 和 Playwright 环境。不会控制硬件。

~~~powershell
python -s -B software/host_pc/geometry_v11/optical_native.py
python -s -B software/host_pc/geometry_v11/table_native.py
python -s -B verification/v11_verify/test_table.py
python -s -B verification/v11_verify/check_current_shape.py Move1 A
python -s -B verification/v11_verify/test_remeasure.py Move1 A
python -s -B verification/v11_verify/test_field_window.py
python -s -B verification/v11_verify/test_follow.py Move1 A --remeasure
python -s -B verification/v11_verify/test_refit_window.py Move1 A
python -s -B verification/v11_verify/test_refit_window.py Move1 A --interrupt
~~~
