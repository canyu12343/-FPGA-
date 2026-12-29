# E99 双立面搜索加速与独立复核

## 在工作站启用

主机已完成 VGA E99、双眼 42 Hz、独立搜索进程及原投影内核的登记时，启动前运行以下命令。

```powershell
python -s -B -X utf8 software/host_pc/geometry_v11/v20/reentry/cold_math/binding.py
python -s -B -X utf8 verification/v20_verify/reentry/test_cold_slot.py
```

新 DLL 和校验保存在本机 `.sim_out/v20/nomination_native`。没有匹配版本时仍按原路径计算，文件不完整或摘要不匹配时拒绝加载。载入前检查本机 NumPy 浮点归约顺序，遇到未验证的方式停止启动。没有运行时编译、系统安装或全局替换。仅在独立进程临时创建的 VGA 地面投影对象上启用两个函数。竞争模型、原始多帧见证、几何复核和逐帧跟踪保持原实现。查看 `solids.routes.nomination_backend_native`，只有进入新提名计算的次数才会计入。

## 独立数值对照

两个候选只用于离线、单线程、同一输入复核。进入外层上下文时，用本机 MinGW 在本目录下临时编译，退出时卸载并删除。内层上下文临时替换模块函数，不能与工作站、接收器或其他求解线程共用进程。编译时间另计。

- `fast_fit.trial()` 保留原线段、Q6 采样、先验和 SciPy 求解器。一次调用合并两眼线残差、面内视差、导数及部分先验计算。入口检查 NumPy 三项点积的加法次序。不通过时停止试验。
- `fast_boundary.trial()` 直接包含原 `v19/cold_scan.cpp` 投影函数。先访问靠近中心的行。行响应上限为 1，乘高斯权重后不足以获胜的行仍检查相机后方射线，省去灰度读取。相同分数取原始最小行号。普通 chart 仍走原函数。

在已设置内存保护、单线程和软件导入路径的私有驱动中，将本目录加入 `sys.path`。每次 `solve_same_input()` 使用同一组不可变输入和新建的求解状态。分别比较原版、只加拟合、只加边界及同时启用的结果。

```python
import fast_fit
import fast_boundary

with fast_fit.trial() as fit, fast_boundary.trial() as boundary:
    reference = solve_same_input()
    with fit():
        only_fit = solve_same_input()
    with boundary():
        only_boundary = solve_same_input()
    with fit(), boundary():
        combined = solve_same_input()
```

核对返回或拒绝、角点、尺寸、评分、见证和取消次序。任何差异都应先定位，不能用近似误差掩盖决策差异。这里的四路对照包装器只在验证脚本使用。工作站只在独立子进程的双立面提名阶段接入通过校验的组合实现。

```powershell
python -B -X utf8 verification/v20_verify/cold_math/test_fast_fit.py -v
python -B -X utf8 verification/v20_verify/cold_math/test_fast_boundary.py -v
```

将 `-v` 换成 `--timing` 可做小样本计时。脚本使用 240 MiB 限额和现有系统余量检查。合成耗时不代表板端吞吐或端到端帧率。合成用例只生成小型几何和灰度条带，边界原版也使用同一份源码构建的投影器。

实板内存中先做 8 组四路对照，其中 6 组返回，2 组均因地面不一致或单平面更能解释箱角而拒绝。原实现、只改拟合、只改边界、同时启用的求解中位数分别为 633、605、596、562 ms。接入后又取 8 组，各求解两次。5 组成功结果和 3 组拒绝、检查顺序一致，5 组成功的中位数从 692 ms 降到 555 ms。结果比较剔除计时字段，保留浮点、数组、掩码与拒绝信息。两批输入不同，不能把两轮节约时间相加。
