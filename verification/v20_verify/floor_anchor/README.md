# 三停地面光度尺度实验

公共入口在 [floor_anchor](../../../software/host_pc/geometry_v11/v20/floor_anchor/__init__.py)。
只检验一个物理量，即同一双目相机、同一支撑面下，三停正交箱体相对双目中点的统一尺度。
不使用箱体尺寸先验、组别、角度标签或评分，不生成视差图，不修改任何原生 Q6。
没有生产入口。已在一条连续合成开发序列完成实算。未验证真实相机收益。

## 同一组三次自动申请的实算

从[完整恢复实验](../../../docs/V20_ROOF_RECOVERY.md)接续，只用同一批 3 × 8 帧校正光度和原生视差估计一个比例，不能按姿态各选一个比例。在重新生成的原始计划与原封存内容逐字节一致后，再计算地面尺度。先固定计划，随后核对每停后三帧 LIVE。输入若混入第 4 至 8 位中的非 LIVE 诊断字段会导致原版复核不一致。这里仅传不可写的原生 Q6 与 `conf & 0x92`，原方案完整复核也必须与前次一致。

| 误差 | 原三停印刷配准 | 加地面光度 |
|---|---:|---:|
| 长 | 0.443% | 0.276% |
| 宽 | 1.075% | 0.910% |
| 高 | 0.224% | 0.057% |
| 体积 | 1.734% | 1.240% |
| 中心距，三停最大 | 0.075% | 0.105% |
| 角点 RMS，三停最大 | 1.988 mm | 2.125 mm |
| 三维交并比，三停最小 | 0.9786 | 0.9817 |

光度估得本次尺度 1.001673377，程序从当前帧重新计算，不能把这个数写成固定补偿。三停的五项误差均低于内部 1.5% 目标，中心距及最大角点误差有所退步。只有一只合成箱，尚无法判断泛化。两次复核通过也只用于离线分析，绝不登记物流件。

```powershell
$p = 'verification/v20_verify/floor_anchor'
$roof = Read-Host '待核对的 roof_motion2 预测 SHA-256'
python -B -X utf8 "$p/trial_floor.py" roof_motion2 $roof floor_new
$pred = Read-Host '上一步 FLOOR 行的完整预测 SHA-256'
python -B -X utf8 "$p/grade_floor.py" floor_new $pred
```

已有的 `floor_trial1` 预测摘要为 `caafc2c2a1b258f95828f6fa863580547e3bcd76a15d943dfef17f0f5582ecdd`，独立评分摘要为 `ac346cef97ad49395f2a5d890bdd3e4efc519280565d8afcc67c13dc8f11e5b8`。只用新标签重现，不覆盖旧文件。

## 接入

每停已有 `still_fast._prepare` 返回的 `Visit` 时，释放该停前八帧前调用一次
`sample(first8, visit)`。传入该停原来的八张只读 HD 缓冲区，不能传入 11 张或 LIVE。
无需重跑 `_prepare`。单停保留 17,600 字节的原生视差中位数及绑定摘要。
`sample` 对原八帧重跑 `still_fast.inspect` 检查曝光与运动。
后续光度比较直接读取 `Visit.train` 和 `Visit.check` 的完整校正图。
只有裁剪图或缺采样时回退。

```python
from geometry_v11.v20 import constrained, floor_anchor, still_fast

visits, floors = [], []
for first8 in three_still_bursts:
    v = still_fast._prepare(first8, cam, reader)
    floors.append(floor_anchor.sample(first8, v))
    visits.append(v)

old = constrained.freeze(visits, confirmed=confirmed, same_support=same_support)
trial = floor_anchor.estimate(visits, old, floors)
# 在打开 LIVE 之前独立封存 old.payload、trial.plan.payload、各自的 digest，
# 以及 trial.reason、trial.scale、trial.proposed 和 trial.audit。
# 然后由原调用方核对时序、曝光独立性与 LIVE 绑定。
report = floor_anchor.review(trial, live_by_stop, independent=independent)
```

- `estimate` 不接收 LIVE。任何数值、支持、几何或印刷检查拒绝时
  `trial.plan is old`、`trial.proposed == False`、`trial.scale == 1.0`。
  审计中保留失败前的诊断值，不能把 `trial_scale` 当做生效值。
- 提出候选时 `trial.plan` 为独立的 `constrained.Plan`。三停候选在
  `trial.plan.unpack()["fits"]["linked"]["candidates"]`，原始初模、连续性
  和其他拟合分支沿用旧记录。新增 `floor_anchor` 字段绑定旧摘要和完整证据。
  `Trial` 本身不替代外层流水的身份核对、源码绑定与独立封存。
- `review` 用相同的三组独立 LIVE 输入，先复核原版，再复核已封存候选。
  两份原始复核保存在 `original` 和 `candidate`。只有原版和候选都通过时
  `used` 才为真，`selected` 为选中的摘要。其余情况返回原摘要和尺度 1。
  外层 `accepted`、`identity_verified`、`accuracy_verified`、`metric_authorized`
  始终为假。单独比较已拒绝的数值候选时，应与复核通过数分开报告。

## 一维几何

固定原三停的法向 n、偏航和三边比例，双目中点为 M = (B/2, 0, 0)。
缩放每个角点 X′ = M + s(X − M)，地面高度由 h 变为
h′ = s(h + n·M) − n·M，三停切平面平移同样绕 M 缩放。
三边和双目中点距离乘 s，体积乘 s³。双眼投影平均位置不动。

取原地面上一条左眼射线。它的预测原始视差为 q，主点差为 d_cx。
保持该射线对应的双眼投影中点不变，新的视差为
q′ = d_cx + (q − d_cx)/s。两眼沿水平方向各移动 ±(q′−q)/2。
每个采样点独立计算地面斜率引起的 q，维持俯仰和横滚时的几何关系。
用 7×7 块的归一化亮度差，按地址等权，三停同一地址先平均。
搜索参数为 (1/s − 1) 乘采样区最大有效视差，单位为像素。
搜索 ±2 px 检查竞争极小值，准入范围 ±0.75 px，候选外壳也检查变化上限。

## 留出与否决

1. 32 px 原生网格，各格查中心和四个 ±5 px 邻点。三停前半组均有足够
   地面支持才参与。排除新旧外壳的左右投影及保护带。交错空间两折，
   每折 24 至 96 点，要求二维跨度和右眼间隔。每停相同地址只算一份空间证据。
2. 用全部前四帧均值确定唯一尺度。另做六个留出组合，每次在另外两停、
   另一种网格奇偶性上只用前半组估尺度。所有估计固定后才检查后半组光度。
   这仅隔离新增光度项，初模与原联合模型仍依据整组八帧。
3. 六折中，各自尺度和共同尺度都须改善留出停、留出地址的后半组误差。
   检查后半组原生支持、纹理和相关性。逐停及合并后分别比较近远与左右区域
   的尺度分歧，检出倾角或机位不符时直接拒绝。没有额外角度参数。
   分区和分停数值只参与否决。64 px 空间聚类的一阶敏感度只作诊断。
4. 按原投影、方向、移动和双眼可见面检查重建。重新建立前半组印刷联系，
   后半组用原 `faceprint.confirm` 复核。复核阶段完整复用 `constrained.review`。
5. 该路径不能区分双目基线整体标定误差与真实物理尺度错误。
   非平地面、纹理重复、强反射、空间覆盖不足或相机移动可能拒绝。
   即使光度通过，来自轮廓、轴向比例或箱体变形的体积误差仍可能存在。

## 微测

在仓库根目录运行 `python -B -X utf8 verification/v20_verify/floor_anchor/test_anchor.py`。
沿用本项目 Win64 测试保护，单核低优先级，提交上限 158 MiB。
输入是局部解析纹理和内存中的合成参数。测试替身覆盖印刷匹配提取和单帧
LIVE 检查，实际执行一维拟合、留出判别、三停几何、印刷判据和原复核控制流。
不打开本地样本、外部计划或评分文件。
