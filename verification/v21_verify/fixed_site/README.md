# 背景变化能否帮助自动找箱

[阶段进展](../../../docs/V21_PROGRESS.md) · [背景算法](../../../software/host_pc/geometry_v11/v21/fixed_site/) · [合成空场](../virtual_rig/empty.py)

## 两个不同问题

1. 仿真中保持同一相机、光照、地面和对焦状态，单独生成移走纸箱、遮挡物和投影后的左右眼。空场只有独立灰度，不带分割和视差真值。另加传感噪声，放回物体的输入照常从灰度做立体匹配。这里测试的是知道哪次拍摄为空场的理想条件。
2. E97 不给算法标记空场或历史检测框。第一遍只保留各组的半分辨率灰度缩略图、地面法向、高度和支撑评分。第二遍逐组排除当前组，在其他相机姿态相容的摆放中按支撑和突出区域面积排序。最多依次尝试四个背景，采用首个两眼外围特征、几何变换和亮度一致的候选。**这一次用到了其他摆放，且可能在当前拍摄之后，候选也可能仍有物体。** 不能当作在线已知空场或连续移动试验。

在每一只眼用灰度映射处理曝光差，用参考图邻域的亮度范围抑制小幅图案错位。当前左目突出地面的可信像素，投到右目后也有足够变化，才能给相应区域投票。只对初选限制区域，最终确认仍用未屏蔽的本次八对数据。没有对原生 Q6 做配准、插值或填补。

## 结果

|输入|有候选区|确认模型|三边通过|四项通过|五项通过|
|---|---:|---:|---:|---:|---:|
|模拟 VGA，9 个完整目标|9|8|4|3|3|
|模拟 720p，9 个完整目标|9|8|6|5|5|
|实拍 E97，21 个目标加 6 空场|9 / 27|0 / 21|0 / 21|0 / 21|0 / 10|

仿真中同样保留两个不完整的目标，两种规格均未误建。对应的无背景 assess 在 VGA 五项也通过 3 个，720p 通过 6 个。**找到变化区域不保证量准外轮廓。**

真实开发组中，7 组有多处变化，6 组未找到稳定配准，3 组变化触边，1 组缺同机位，1 组缺少共同变化。其余 9 组中有 3 组轮廓断裂、2 组多前景、2 组初始几何不符、2 组缺边。和历史 19 个成功模型的左眼投影外接矩形比较，计入漏框后 IoU 大于 0.70 的只有 3 个。历史框只用于评分后的诊断，不是人工标注。没有模型时空场误报 0/6 不构成安全性证据。

停止自动从其他摆放选择背景的路线。保留已有单次 refine 和现场确认过的空场流程，不增加队友采集要求。

## 复现

```powershell
python -B -X utf8 verification/v21_verify/virtual_rig/test_empty.py
python -B -X utf8 verification/v21_verify/fixed_site/test_fixed.py -v
python -B -X utf8 verification/v21_verify/pg200/fixed_trial.py

# 仅限已有 E97 开发回放和原生组件的电脑
$run = 'static_' + (Get-Date -Format 'MMddHHmmss')
python -B -X utf8 verification/v21_verify/fixed_site/trial.py $run
if ($LASTEXITCODE -ne 0) { throw '预测中止' }
$sha = (Get-FileHash ".sim_out/v21/field_profile/$run/predictions.json").Hash.ToLowerInvariant()
python -s -B -X utf8 verification/v21_verify/fixed_site/trial.py $run $sha
```

合成空场 4 项测试通过。覆盖两种规格、重复性、地面双眼关系、去除投影和遮挡。场景差分 5 项测试通过。E97 使用原 field_profile 的独立封签和评分进程。预测摘要为 `cfadbc97bad5a67231e5a45a42560388846cd80d1ee7c3a84af97b4f3639a2b6`，汇总摘要为 `6bb3d587c42b5c831074fa68e1c904c3ef599dacff909a15afdeeba168782d42`。只在本机保留汇总所需的数值和原始开发材料。
