# OmniStereo V21 · 自主选视角与抗遮挡建议模块 (`next_view`)

本模块为完全自包含的纯 Python + NumPy 下一最佳视角（NBV）规划组件，仅使用当前观测到的候选箱体模型、双目内参以及历史观测方向与质量，输出可比较的下一视角建议。

> **安全边界**：本模块仅输出取景建议（`advisory_only=True`），**绝不签发实测许可或精度认证**（始终输出 `metric_authorized=False`、`accuracy_verified=False`、`measurement_pass=False`）。原单次精测、Q6 核验、同箱确认与拒测链路须完整保留。

---

## 一、坐标系、旋转契约与接口

- **坐标系**：左目校正相机坐标（`+X` 右、`+Y` 下、`+Z` 向前），单位毫米（mm）；右目主光心 `(+baseline_mm, 0, 0)`，名义视差 $d = f_x B / Z + d_{cx}$，$u_R = u_L - d$。
- **运动假设**：相机静止，箱底中心 `bottom_center_mm` 近似不动，绕竖轴 `up_axis`（`e_H[1] < 0`，由底面指向顶面）旋转。
- **有符号相对角 `delta_deg`**：遵循绕 `up_axis` 右手定则（与 `quality/pose_advice.py` 一致）：`delta_deg > 0` 表示画面右端向远处（`+Z`）转（`away="right"`），`delta_deg < 0` 表示画面左端向远处转（`away="left"`）。
- **核心选角指标**：在双目视野/视差/路径连续性及 13×11 扫描线内点支撑约束之上，构建共享几何 $\theta = [L, W, H, c_{b,x}, c_{b,y}, c_{b,z}]^T$ 与每停 6-DOF 冗余姿态 $p_k$ 的分块 Schur 补边际 Fisher 信息矩阵，并在容差管（默认 `±5°`，无解回退 `±2.5°`）内取名义与最坏点加权风险，同时加入双壁防掠射与视差滑移安全裕量。
- **轻量入口**：`propose(model, camera, history=None, *, config=None)`，支持 `BoxModel`、`(8, 3)` 任意顺序八角点或字典输入，返回 `action`（`turn` / `stop` / `reposition` / `reject`）、`delta_deg`、`away`、`tolerance_deg`、`reposition_hint`、`reason`、`reason_zh`、`observability_before/after` 及安全标记。

---

## 二、性能优化与数值等价性（VGA 短基线实测）

保持原有接口、候选角集合、权重、容差、拒绝与早停判据**完全不变**，通过三项等价加速重构实现 10 倍以上提速：
1. **单次 `propose` 不变量预计算**：复用 `ProposalWorkspace`（先验矩阵、8 角点局部偏斜张量、距离/体积梯度）与一次旋转投影扫描结果。
2. **全角度批处理**：`inspect_faces_batch` 以无填充一维活跃扫描线 + 预除斜率 + `reduceat` 批量计算所有候选探针角的双目 13×11 支撑与内点；`view_effective_information_batch` 与 `summarize_information_batch` 对固定 12 棱与内点批组装并单次批求解 Schur 补与协方差逆。
3. **去重探针缓存**：相邻 `5°` 候选共享 `±5°` 容差探针角，每个唯一角度仅计算一次。

在项目短基线 VGA（`B=30.185, fx=fy=613.25, cx=320, cy=240, d_cx=0, 640×480`，单进程单线程）上的前后对照：

| 指标（首停 `propose(turn)`，N=90） | 优化前 | 优化后 | 加速比 |
|---|---:|---:|---:|
| P50 耗时 | 130.92 ms | **12.92 ms** | **10.1×** |
| P95 耗时 | 136.76 ms | **16.32 ms** | **8.4×** |
| 平均耗时 | 117.13 ms | **12.21 ms** | **9.6×** |
| 16 项锁定用例动作/转角/容差/理由一致 | — | **16/16 完全一致** | — |
| 16 项锁定用例风险量与增益最大浮点误差 | — | **`0.000e+00`** | — |
| 批处理与标量 6×6 Fisher 原始浮点最大相对误差 | — | **`< 1e-10`**（风险 `< 1e-12`） | — |

---

## 三、快速运行与接入建议

```powershell
Set-Location D:\FPGA
python -B -X utf8 software/host_pc/geometry_v11/v21/next_view/demo.py
```

- 接入时仅在原静置精测或自动三视角确认观测后，传入当前候选模型、标定内参与历史相对角/质量，将结果仅用于界面引导或离线日志对比；严禁跳过原 8 帧精测、Q6 核验、同箱确认与拒测链路。
- 完整纯合成对照数据与方法边界见 [verification/v21_verify/next_view/README.md](file:///D:/FPGA/verification/v21_verify/next_view/README.md)。
