# `v21_verify.face_phase` — 箱面光度模块纯人造内存验证套件

## 约束与运行方式

本目录仅包含纯人造内存单测，不读写任何实拍图像、标定、日志或落盘产物，不调用外部 matcher，强制单进程单线程低优先级运行，并在运行前及各测试间检查可用物理内存（`< 1.7 GiB` 立即中止）与峰值内存（`< 260 MiB`）。

运行命令（先 `cd D:\FPGA`）：

```powershell
cd D:\FPGA
$env:OMP_NUM_THREADS='1'; $env:OPENBLAS_NUM_THREADS='1'; $env:MKL_NUM_THREADS='1'; $env:NUMEXPR_NUM_THREADS='1'
python -B D:\FPGA\verification\v21_verify\face_phase\test_face_phase.py
```

## 名义测试配置

- 短基线：`baseline_mm = 30.185`
- VGA：`640x480`，`fx = fy = 613.25`，`d_cx = 6.0`
- 720p：`1280x720`，`fx = fy = 1060.0`，`d_cx = 12.0`
- 3D 渲染基础：复用 `verification/v21_verify/virtual_rig` 的纯解析双目光线投射与程序化纹理，所有数据驻留内存。

## 测试矩阵与实测结果（单线程低优先级 CPU）

| 测试项 | 覆盖内容 | 关键结果 |
|---|---|---|
| `contract_and_no_wh` | 缺省 `width/height`、6 面角点编号、无绝对尺寸/发布权限字段、背面拒收 | 通过（3/3 可见面可信，3/3 背面 `back_facing`） |
| `zero_bias_and_pm025` | VGA & 720p，`0.00 / +0.25 / -0.25 px` 精确注入（多偏航角） | VGA: 均值偏误 `-0.0027..-0.0065 px`，MAE `0.0056..0.0090 px`，max `0.0396 px`；720p: 均值偏误 `-0.0001..-0.0008 px`，MAE `0.0018..0.0024 px`，max `0.0081 px` |
| `3d_corner_drift` | 3D 角点 Z 漂移（VGA `+10.94 mm` / 720p `+6.33 mm`，约 `+0.25 px`） | VGA 3/3 面 MAE `0.0078 px`；720p 3/3 面 MAE `0.0086 px` |
| `exposure_and_slant` | 55°–62° 大斜角 + 俯仰/滚转 + 右眼 `0.65x..1.40x` 增益与 `±14..22` 偏置 + `±0.25 px` 注入 | 12/12 可见面全部可信，MAE `0.0011..0.0059 px`，max `0.0111 px` |
| `constant_low_texture` | 常色、高噪声常色、线性亮度坡面、纯水平条纹、`virtual_rig` 哑光白箱 | **误接收 `0 / 24`**（21 `low_texture`，3 `repetitive_pattern`） |
| `repetitive_patterns` | 竖向正弦/方波条纹、棋盘格、斜条纹、重复条码（VGA & 720p，含旋转顶面与倾斜侧面） | **误接收 `0 / 26`**（24 `repetitive_pattern`，1 `low_texture`，1 `insufficient_interior`） |
| `edge_contam_occlusion` | 右眼边界 4px 环带随机污染 + `virtual_rig` 3D 前景遮挡物 | 边缘污染下 3/3 面可信 max 误差 `0.0159 px`；3D 遮挡下 4/6 面可信（max 误差 `0.0039 px`），2/6 被遮挡面安全拒收 |
| `large_deviation` | `±4.5 px`、`+9.0 px`、`-8.5 px` 大偏离注入 | **误接收 `0 / 15`**（10 `large_deviation`，5 `low_correlation`） |
| `patch_inplane_grad` | `return_patches=True`，`2.5°` 偏航角误差下面内视差残差梯度恢复 | 3/3 面拟合成功，最大梯度误差 `0.1246 px/面跨度` |
| `runtime_and_memory` | 单线程单次 `observe` 耗时与进程峰值工作集 | VGA `177 ms`，720p `259 ms`，峰值 RSS `157.6 MiB`（`< 260 MiB`） |

## 局限说明

- 上表统计来自纯解析合成渲染与程序化纹理。真实传感器、光学畸变和反光条件需要单列。小投影面、局部遮挡可能触发拒收，合成场景中的零误接收不能推广到其他场景。
- [实拍对照](../range_phase/)显示，即使局部光度残差方向明确，直接修正箱心或整体尺度也可能损害量值。该分支保持独立诊断用途。
