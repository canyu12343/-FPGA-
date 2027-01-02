# OmniStereo V21 独立双目长方体虚拟试验台 (`virtual_rig`)

纯合成、可控误差的双目长方体虚拟试验台模块，用于独立交叉验证新的几何求解器。不依赖实拍图像、标定文件、硬件板卡或 RTL 仿真；固定种子逐个生成，全部数组驻留内存，不写入图像库或大型文件。

---

## 模块结构

- `__init__.py`：对外统一入口 `scene(...) -> (obs, truth)` 及 `default_camera`、`project_points`、`Q6NoiseConfig`。
- `geometry.py`：标称/真实双目针孔相机模型、支撑面坐标架、可控支撑面噪声、二进制角点索引长方体与前景遮挡物几何。
- `textures.py`：固定种子的程序化纹理生成（多尺度纹理地面、印刷纸箱 `print`、低纹理白箱 `white`、前景遮挡块）。
- `render.py`：双眼精确针孔逐射线-平面/四边形求交渲染器、解析软阴影（Ray-OBB 半影）与接触 AO、2×2 超采样抗锯齿、有限光学 PSF / 景深模糊、传感器噪声及左右眼半遮挡计算。
- `disparity.py`：明示解析加噪的左目 `uint16` Q6 视差模拟器，各项误差源可独立开关。
- `test_virtual_rig.py`：单进程单线程自测脚本，覆盖重投影、共视面纹理一致性、左右眼几何与基线比例误差、Q6 零噪声与正负偏差、支撑面噪声、0.5–3.0 m 及 640×480 / 1280×720 覆盖、遮挡/截断/极薄箱反例，并输出实测耗时与内存峰值。

---

## 坐标与数学约定

与 `software/host_pc/geometry_v11/{measure.py,panels.py,joint/lines.py}` 保持严格一致：

1. **左目校正坐标系（单位 mm）**：`+x` 向右、`+y` 向下、`+z` 向前；左眼光心在 `(0, 0, 0)`，真实右眼光心在 `(B_true, 0, 0)`，真实双目中点 `M_true = (B_true / 2, 0, 0)`。
2. **双目投影与视差**：
   - 左目：`u_L = fx * X / Z + cx`，`v_L = fy * Y / Z + cy`
   - 右目：`u_R = fx * (X - B_true) / Z + (cx - d_cx)`，`v_R = fy * Y / Z + cy`
   - 真实视差：`d_true = u_L - u_R = fx * B_true / Z + d_cx`
   - Q6 视差：`q = round(64 * d_meas)`（`uint16`，含 `d_cx`，无效像素 `q == 0` 且 `valid == False`）。
3. **误差参数定义**：
   - `bias_px`：加在 Q6 视差上的系统偏差（正值表示测得视差偏高，即 `d_meas = d_true + bias_px + noise`）；双眼图像 `eyes` 仍严格遵循真实物理双目几何。
   - `scale_error`：真实基线相对标称基线的比例偏差，`B_true = B_nom * (1 + scale_error)`；物体中心到真实双目中点 `M_true` 的斜距始终严格等于 `distance_mm`。
4. **支撑面方程**：`n · X + h = 0`，`n` 为朝向相机的单位法向（世界向上），`h > 0` 为支撑面到左眼光心的垂直距离（mm）；箱体底面位于 `n_true · X + h_true = 0`，箱体上方满足 `n_true · X + h_true > 0`。
5. **长方体 8 角点二进制索引 (`corners`, shape `(8, 3)`)**：
   - `+1`（bit 0）：从底面到顶面（沿 `+n_true`，长度 `H = dims[2]`）
   - `+2`（bit 1）：底面第一轴 `e_u`（长度 `L = dims[0]`）
   - `+4`（bit 2）：底面第二轴 `e_v`（长度 `W = dims[1]`）

---

## 接口说明

```python
from verification.v21_verify.virtual_rig import scene, Q6NoiseConfig

obs, truth = scene(
    seed=42,
    width=640,                      # 支持 640 (默认高 480) 与 1280 (默认高 720) 等
    distance_mm=1000.0,             # 物体中心到真实双目中点的斜距 (默认覆盖 500~3000 mm)
    yaw_deg=34.0,                   # 箱体在支撑面内的偏航角
    dims_mm=(270.0, 138.0, 180.0),  # (L, W, H) mm
    material="print",               # 'print' (印刷箱) 或 'white' (白箱)
    bias_px=0.0,                    # Q6 系统视差偏差 (px, 正值偏高)
    scale_error=0.0,                # 真实基线相对标称的比例误差
    occlusion=False,                # 是否加入真实 3D 前景遮挡物
)
```

### 扩展可选参数

- 相机与机位：`height=None`, `baseline_mm=85.0`, `fx=None`, `fy=None`, `d_cx=None`, `pitch_deg=32.0`, `roll_deg=0.0`, `aim_offset_deg=(0.0, 0.0)`（可用于构造截断反例）。
- 光学与成像：`aa_samples=2`（1/2/3）, `blur_sigma_px=0.45`, `dof_strength=0.12`, `sensor_noise_std=1.0`。
- 支撑面观测噪声：`plane_angle_noise_deg=0.35`, `plane_h_noise_mm=1.5`（设为 `0.0` 可得无噪精确支撑面）。
- 解析 Q6 噪声开关：
  - 总开关：`q6_noise=True`（设为 `False` 即零噪声模式，仅保留 `bias_px` 与 Q6 1/64 量化）或传入 `q6_config=Q6NoiseConfig(...)`。
  - 独立分项开关：`q6_correlated_bias`、`q6_pixel_noise`、`q6_boundary_contamination`、`q6_half_occlusion`、`q6_random_dropout`（均为 `bool | None`）。

### 返回契约

- `obs` **仅包含 6 个键**（绝不混入任何真值）：
  - `cam`: `dict` (`fx`, `fy`, `cx`, `cy`, `d_cx`, `baseline_mm`, `width`, `height`)，为标称校正相机参数。
  - `eyes`: `(left_u8, right_u8)`，各为 `(H, W)` `uint8` 灰度图。
  - `q`: `(H, W)` `uint16` 左目 Q6 视差（含 `d_cx`，无效为 `0`）。
  - `valid`: `(H, W)` `bool`，与 `q > 0` 严格等价。
  - `n`: `(3,)` `float64` 单位法向（近似支撑观测）。
  - `h`: `float` 支撑面距离 mm（近似支撑观测）。
- `truth` 包含真值与独立评分诊断：
  - `corners`: `(8, 3)` `float64` 左目 3D 角点（mm）。
  - `dims`: `(L, W, H)` `tuple[float, float, float]`（mm）。
  - `rig_range_mm`: `float`（精确等于 `||center - M_true||`）。
  - `center_mm`, `left_range_mm`, `axes`, `n_true`, `h_true`, `cam_true`, `corners_uv_left`, `corners_uv_right`, `clipped_left`, `clipped_right`, `clipped`, `visible_faces`。
  - `masks`：`silhouette_left/right`（无遮挡完整轮廓）、`visible_mask_left/right`（去除前景遮挡的可见箱体区域）、`face_id_left/right`、`occluder_mask_left`、`half_occluded_left`。
  - `depth_left_mm`, `disp_true_px`, `diagnostics`。

---

## 运行自测

在仓库根目录 `D:\FPGA` 下执行（单进程、数学库单线程）：

```powershell
Set-Location D:\FPGA
$env:OMP_NUM_THREADS='1'; $env:OPENBLAS_NUM_THREADS='1'; $env:MKL_NUM_THREADS='1'; $env:NUMEXPR_NUM_THREADS='1'
python -B -X utf8 verification/v21_verify/virtual_rig/test_virtual_rig.py
```

---

## 简化假设与未覆盖现象（诚实说明）

本试验台定位为**几何与受控误差机理的快速独立交叉验证工具**，刻意做了以下物理与传感器简化，不能替代实拍与硬件在环验证：

1. **Q6 为解析加噪模型，非真实 FPGA SGM / Census RTL 流水线**：虽已显式模拟相关低频偏差、纹理相关噪声、深度边界前景色膨/混合污染、半遮挡失效与随机斑块失效，但不涵盖真实 Census 局部周期性纹理误匹配、SGM 路径条纹拖影（streaking）、固定视差搜索窗口截断（如最大视差上限溢出）或亚像素插值像素锁定（pixel-locking）的精确统计分布。
2. **理想已校正针孔光学模型**：不含真实镜头径向/切向畸变残留、极线垂直校正误差（vertical epipolar residual `dv != 0`）、双目焦距/旋转标定残差（当前仅通过 `scale_error` 显式建模基线比例误差）、色差或卷帘快门果冻效应。
3. **纯漫反射 Lambertian 材质与单向软阴影**：为保证共视面物理纹理一致性，未建模胶带/塑膜/光滑纸面的镜面高光（specularity）、视角相关反光饱和、次表面散射、全局多次漫反射互照（color bleeding）及复杂环境多光源。
4. **传感器成像简化**：未建模自动曝光/增益差异引起的左右眼亮度/Gamma 失配、镜头暗角（vignetting）、死点/列固定模式噪声（FPN）、饱和过曝溢光（blooming）及 Bayer 去马赛克伪影。
5. **理想刚性尖角长方体与无限平坦支撑面**：箱体为几何完美直角六面体，未模拟纸箱鼓胀变形、折痕塌陷、圆角倒边、翘起胶带/提手、非平面支撑桌台或复杂多物体杂乱背景。
6. **单遮挡块反例**：`occlusion=True` 使用单个规则纹理前景方块产生真实双目遮挡与半遮挡，未覆盖透明/反光遮挡物、运动手部遮挡或细网状遮挡。
