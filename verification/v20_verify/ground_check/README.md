# 同一八帧内的支撑反证

只对两个预先指定的地面假设做对照。无文件、设备、拟合、重试、优胜判定或放行操作。保留原判，包括拒测。请在独立的内存分析进程里、A/B 判定结束后调用，不放进实时循环。

## 临时接法

在项目根目录运行原有离线驱动，完成其 NumPy 和 OpenCV 初始化后使用下列代码。A、B 为同一八帧、同一运动掩膜下两个 `acquire.cold` 初始结果。不要传经过复核或跟踪重排的角点。

```python
from verification.v20_verify.ground_check import compare
def top(initial):
    return initial.proposal if initial.proposal["method"] == "top" else None
row = compare(A.evidence, cam, A.chart, B.chart, zones=A.zones,
              boxes=(A.proposal, B.proposal), lid_a=top(A), lid_b=top(B))
```

若 B 在 `competing_methods` 或 `no_roof_range` 被否决，直接用同次异常栈中 `acquire.cold` 的局部变量。无需使被否决的分支继续运行。

```python
import traceback
loc = next(f.f_locals for f, _ in traceback.walk_tb(exc.__traceback__)
           if f.f_code is acquire.cold.__code__)
row = compare(A.evidence, cam, A.chart, loc["chart"], zones=A.zones,
              boxes=(A.proposal, loc.get("sides")), lid_a=top(A), lid_b=loc.get("lid"))
del loc
```

也接受 `trace["floor"]` 或 `ground.fit` 的三元 ndarray 视差平面。在 `inconsistent_floor` 栈中可用 `compare(ev, cam, plane, (halves[0][0]+halves[1][0])*.5, zones=zones)` 检查全票重拟合相对起点的漂移。此时没有物体轮廓，不能把下半图都当桌面。只记录标量报告，及时释放栈、证据及输入。

## 读数

* 投影使用原校正双目第 4、8 帧，各取一帧。以两眼横坐标中点固定 11×11 窗，按各平面解析转移灰度，包含主点差。A/B 及中间视差 ±1 px 对照共享完整可见窗口，排除运动掩膜及所有传入轮廓。Q6 只在共同的整数左地址读取，绝不重采样。
* `lower` 是下半图，`below_hull` 限于所有轮廓下方，`below_base` 再限于各底面投影共有的横向范围。`upper` 可能含墙面。`lower_no_vote` 表示同组整数地址三种票掩膜均为空，邻域仍可能有关联。镜头、标定和曝光共用，光学量不是独立真值。
* `q6_adv_b_px` 是每窗全票平均绝对误差 A−B 的中位数，`adv_b_half1/2` 是各帧 ZNCC 的 B−A 中位数。三者正号都倾向 B。`common` 是有原生票且两个时刻平均相关性都高于 ±1 px 平均对照的窗口数。`q6_b_photo_a` 等只比较同窗同向的两次光学结果。两次不一致或打平不记方向。无纹理、弱对照、假设步长极小或近区覆盖不足时保留未知，勿据计数放行。
* `lid` 固定 A 箱顶前折线两端 F、后沿射线 r 及原纵深方向 m。沿 m 的跨度为 `(m·r)(n·F)/(n·r) − m·F`。`pitch_mm_per_degree` 为绕相机 x 轴微转的解析导数。`fixed_ray_delta_mm` 只改变法向，`actual_lid_delta_mm` 是两个箱顶的角点 1→5 边长差，未必是排序后的第二维。射线来自原提名。若 `a_closure_mm` 不接近零，或轴向、前沿位置明显跳变，不能将剩余差归因于地面。

若多组近区纹理反复反对 Q6 偏好的平面，且固定射线能解释实测纵深变化，优先排查 Q6 误吸附。若光学与 Q6 同向但实际跨度变化远超固定射线预测，应先定位前折线或后沿跳变。只凭高灵敏度不能断定地面有偏。

微型合成自测用 `python -s -B -X utf8 verification/v20_verify/ground_check/test_ground_check.py -v`。

## 第一次实机对照

两个假设事先确定为 A 原地面、B [固定支撑](../floor_stability/README.md)。16 个连续曝光窗口，12 个有同一运动掩膜、可对照地面和完整轮廓。这 12 组原版初模都走双立面，不能用顶面转移结论解释。B 的俯角估计比 A 低约 0.66°～1.07°，属于算法间差别，没有外部角度真值。

- 下半图共同可比较 3109 处。原生 Q6 和双眼相关性都支持 A 的有 1487 处，都支持 B 的有 893 处。两者支持方向相反的分别为 176、209 处。其余没有两次光度的同向票。
- 只看箱底下方可用窄带，12 组共 135 处。双方都支持 A 的 14 处，都支持 B 的 32 处。Q6 支持 A、光度支持 B 的 15 处，相反的 18 处。局部数量小，重复场景中的多次观测也不独立。两个区域支持方向并不一致。
- 不将这些计数送回求解器，不改变原始拒因。目前没有证据用角度的常数偏移纠正尺寸。
