# V21 双目静止判定加速核（`still_kernel`）

仅用于两次原生静置曝光的左右原始眼（`raw_left`/`raw_right`，字节 0/1）光学稳定性比对，等价于 `burst.change(a[field].copy(), b[field].copy())`（保留 6×6 窗口、`[3:-2:2, 3:-2:2]` 与 `[::3, ::3]` 采样、`1.4826` MAD 噪声估计及严格 `<= 1.0` 判定）。不对有效深度、相机身份或发布权限作任何保证。

## 用法（在 `D:\FPGA` 下执行）

```powershell
# 1. 单独编译（输出至 .sim_out/v21/still_kernel/，不改 PATH）
python -B -X utf8 -c "import sys; sys.path.insert(0, 'software/host_pc'); from geometry_v11.v21 import still_kernel; print(still_kernel.build())"

# 2. 合成对照与单测
python -B -X utf8 verification/v21_verify/still_kernel/test_still_kernel.py
```

```python
from geometry_v11.v21 import still_kernel

left_score, right_score = still_kernel.compare(a, b)
is_still = (left_score <= 1.0) and (right_score <= 1.0)
```

- `a, b` 必须为同形状 `(480, 640)` 或 `(720, 1280)`、只读（`writeable=False`）、C-contiguous（步长 `(W*7, 7)`）、精确匹配原生 7 字节 `DTYPE` 的 `np.ndarray`。
- 显式编译后再运行 `compare()`。若库文件缺失、源码变化、文件摘要或调用约定不符，模块会抛出 `StillKernelError`，不会临时编译。

## 这次快在哪里

旧方法每次分出两眼后调用 OpenCV 和 NumPy。新方法直接读取原始交错字节，对每一眼分别计算同一组窗口和中位数。比较顺序在两种实现间交替，计时只含一对双眼图像的静止判定，未计入匹配、建模和画面刷新。

|单线程，毫秒|原方法中位|新方法中位|中位耗时比|
|---|---:|---:|---:|
|640 × 480|4.048|0.757|5.34 倍|
|1280 × 720|11.471|2.103|5.46 倍|

- 本机 4 项测试通过，14 对合成图覆盖纯灰、单眼变化、梯度、奇偶边界、噪声和亮度临界值等情况。双眼分数最大绝对差为 0，判定相同。测试进程峰值 111.0 MiB。
- 在另一次开发实拍复核中，27 组八帧各取首对与后 7 对分别比较，378 个单眼分数也与原方法一致。没有向库内加入现场图片。
- OpenCV 对 6×6 窗求平均可选择乘倒数或直接除法，两者在单精度下会有末位差异。切换 OpenCV、NumPy、编译器或处理器后应先做成对复核。接入实验在任一眼离 1.0 不超过 0.0001 时调用原方法重新决定，不以误差容许值放宽验收。
