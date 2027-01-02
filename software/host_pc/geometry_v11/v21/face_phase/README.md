# `geometry_v11.v21.face_phase` — 箱面双目光度独立复核模块

## 定位与边界

本模块为 OmniStereo V21 提供**纯几何-光度数值法**的逐面双目视差残差观测，用于已有立体建模之后辅助估计各面整体漂移或面内残差梯度：

- **仅在有纹理可见面内部**使用原灰度像素做局部光度补充，利用**三维平面投影诱导仿射视差模型**对齐右眼像素；
- **不做整图立体匹配**，不替代 FPGA Q6；
- **不输出绝对尺寸**（无长宽高/毫米尺度），**不给可发布/放行权限**；
- 纯 NumPy 实现，无机器学习，不按场景标签分支，无设备/文件 I/O，不依赖多线程。

## 入口与接口

```python
from geometry_v11.v21.face_phase import observe

faces = observe(corners, cam, eyes, return_patches=False, config=None)
```

### 输入参数

- `corners`: `np.ndarray`，形状 `(8, 3)`，左校正目坐标系毫米值，二进制编号：
  - `bit 0 (+1)`：相邻偶数到奇数为竖直向上（底面 -> 顶面）；
  - `bit 1 (+2)`：轴 1；
  - `bit 2 (+4)`：轴 2。
- `cam`: 字典，必需键 `fx, fy, cx, cy, baseline_mm, d_cx`（`width / height` 可缺省，自动从 `eyes[0].shape` 获取）。
  - 投影约定：`d = fx * baseline_mm / Z + d_cx`，`u_R = u_L - d`，`v_R = v_L`。
- `eyes`: `(left_u8, right_u8)` 校正后单通道 `uint8` 灰度图二元组。
- `return_patches`: `bool`（默认 `False`）。设为 `True` 时在每个面的 `patches` 中返回稳定块级观测，支持下游拟合面内视差残差梯度。
- `config`: 可选 `FacePhaseConfig`，覆盖数值阈值。

### 返回结构

返回长度为 6 的 `tuple[FaceObservation, ...]`（按二进制 6 个箱面固定顺序）：

- `face_id` (`0..5`), `name`, `axis` (`0/1/2`), `side` (`0/1`)
- `corner_indices`: `tuple[int, int, int, int]` — 该面在 `corners` 中的 4 个角点编号（按四边形边界循环序）
- `visible`: `bool` — 是否双目共视且与画面重叠
- `trusted`: `bool` — 该面光度修正量是否可信
- `reason`: `str` — 可信时为 `'ok'`，否则为明确拒收原因：
  - `'back_facing'` / `'out_of_frame'` / `'insufficient_interior'`
  - `'low_texture'`（常色、弱纹理、纯水平条纹、线性光照坡面或过曝饱和）
  - `'repetitive_pattern'`（条纹、棋盘格、斜条纹、重复条码等周期纹理）
  - `'large_deviation'`（全局相关峰落于可信残差窗口之外）
  - `'low_correlation'`（相关性不足、极性反转或严重失配）
  - `'inconsistent_patches'` / `'insufficient_valid_patches'`（遮挡或边界污染导致块间不一致/有效块不足）
- `delta_d_px`: `float | None` — 稳健常量修正量 `observed disparity - model disparity`（px），不可信时为 `None`
- `sigma_px`: `float | None` — `delta_d_px` 的不确定度估计（px，融合块级 Cramér-Rao 精度与块间离散度）
- `mad_px`: `float | None` — 有效块间稳健离散度（`1.4826 * MAD`，px）
- `n_candidates` / `n_valid_patches` / `n_inlier_patches`: 候选安全内块数 / 局部合格块数 / 面级共识内点数
- `mean_zncc`, `cos_incidence`, `disp_gradient_uv` (`dd/du, dd/dv`)
- `plane_residual_grad_st`: `tuple[float, float] | None` — 合格内点空间覆盖良好时给出的面内线性残差梯度诊断 `(d(delta_d)/ds, d(delta_d)/dt)`（px / 面跨度）
- `reject_counts`: `dict[str, int]` — 块级拒收原因计数明细
- `patches`: `tuple[PatchObservation, ...]` — `return_patches=True` 时包含 `(u, v, s, t, d_model_px, delta_d_px, sigma_px, zncc, gain, bias, inlier)`

### 六面角点编号表

| `face_id` | `name` | 固定位 | `corner_indices` |
|---|---|---|---|
| 0 | `bottom` | `bit0 = 0` | `(0, 2, 6, 4)` |
| 1 | `top` | `bit0 = 1` | `(1, 3, 7, 5)` |
| 2 | `axis1_neg` | `bit1 = 0` | `(0, 4, 5, 1)` |
| 3 | `axis1_pos` | `bit1 = 1` | `(2, 6, 7, 3)` |
| 4 | `axis2_neg` | `bit2 = 0` | `(0, 2, 3, 1)` |
| 5 | `axis2_pos` | `bit2 = 1` | `(4, 6, 7, 5)` |

## 核心数值方法

1. **精确平面视差对齐**：由面四角拟合外法向与平面方程 $n \cdot X = p$，得到严格仿射模型视差 $d_{\text{model}}(u,v) = a_u u + a_v v + a_0$，直接在右眼对应整数行 $v$ 的连续横坐标 $u_R(u,v;\delta) = (1 - a_u)u - a_v v - a_0 - \delta$ 上做 1D 浮点 Catmull-Rom 三次插值与解析求导（避免前平行假设偏差与 OpenCV 定点查表量化）。
2. **双目严格内缩防边缘污染**：对左、右投影四边形及图像边界同时施加补丁半宽、三次插值支撑、残差搜索余量与边缘保护带共 12 条半平面约束，并将候选块布在面局部 $(s, t)$ 网格上。
3. **无纹理与坡面拒收**：平滑后标准差、极线方向水平梯度 RMS、以及梯度与 $\text{span}(1, I)$ 正交比（从数学上消除与仿射曝光参数共线的线性/指数亮度坡面）。
4. **多层次重复纹理拒收**：局部水平自相关 ZNCC（含半像素短周期因果检测）、宽窗互相关次峰回弹检测，以及透视反投影到面局部 $(s,t)$ 的 `64x64` 2D 无偏 FFT 自相关（对倾斜/旋转棋盘格与斜条纹尺度与视角不变）。
5. **仿射曝光不变亚像素求解**：先宽窗（默认 $\pm 6$ px）向量化 ZNCC 粗搜以识别大偏离与次峰，再在可信窗（默认 $\pm 2.5$ px）内用 3 参数高斯-牛顿联合优化 $(\delta, \alpha, \beta)$（$\alpha R(\delta) + \beta \approx L$），从 $3\times 3$ 信息矩阵 Schur 补导出单块不确定度。
6. **面级稳健聚合**：中位数 + MAD + Tukey biweight IRLS 抑制局部遮挡或残留边界异常块，要求足够内点数、内点比例与空间跨度后方才置 `trusted=True`。

## 已知局限

- 仅适用于**局部小残差复核**（默认 $|\delta| \le 2.5$ px）；角点预估存在大错位时应主动拒收而非强行大范围搜索。
- 依赖校正后严格行对齐（$v_R = v_L$）；若存在显著垂直视差（$> 0.5$ px）将降低 ZNCC 并触发保守拒收或引入小偏差。
- 对**强镜面高光/非朗伯反射**（左右眼高光位置随视角移动而非随表面纹理移动）无法由仿射曝光模型完全消除，若高光占据大面积内点可能带来局部偏置。
- 极小投影面（安全内缩后不足 5 个不重叠补丁）或纯白/纯色无纹理面将主动拒收，无法提供光度补充。
- 纯 NumPy 单线程耗时在 VGA 约 170–180 ms、720p 约 250–260 ms，适合低频复核/离线评估而非实时高帧率前端。
