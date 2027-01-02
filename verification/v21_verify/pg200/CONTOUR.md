# 灰度图到八角点，逐步定位误差

[原始对照](README.md) · [无框实拍检验](../field_profile/) · [总进度](../../../docs/V21_PROGRESS.md)

## 测的是什么

- [profile_trial](profile_trial.py) 只检验支撑面坐标中的几何假设。设射线在该坐标中的分量为右、下、前。用右/前作水平方位，下/前作竖直斜率，将去掉主点差的视差除以前向分量。每个竖直墙面的换算视差对水平方位是仿射函数。比较前面交点、顶面和背面交点可恢复近棱方位、偏转角、最近壁距离与顶部高度。没有插值填补原生视差。
- [contour_trial](contour_trial.py) 只考核提名。先在左右图投影同一条棱，沿法向寻找跨多段、同极性且两眼一致的灰度变化，用净阶跃与累计总变差约束重复条纹。将两眼的线位置、面内 Q6 与支撑面合入同一刚体。第一轮搜索半径 9 px，第二轮 3 px。边缘无法解析、投影越界、深度不支持时拒绝。
- [review_trial](review_trial.py) 使用 [assess](../../../software/host_pc/geometry_v11/v21/assess/)。先固定要求哪两个面，再比较时间前后半窗、可见性、实体范围和最后一帧 D96 原生视差。只将同时通过的候选列为成模。输入要求为 8 对同一静止物体的新曝光，接口不证明设备来源、实物身份或尺寸准确性。

```powershell
# 先按本目录 README 准备已核验的 CPU 依赖
python -B -X utf8 verification/v21_verify/pg200/test_optics.py -v
python -B -X utf8 verification/v21_verify/silhouette/test_lines.py -v
python -B -X utf8 verification/v21_verify/pg200/profile_trial.py ideal
python -B -X utf8 verification/v21_verify/pg200/contour_trial.py stereo
python -B -X utf8 verification/v21_verify/pg200/review_trial.py stereo --compare
python -B -X utf8 verification/v21_verify/pg200/review_trial.py shifted --compare
```

## 同场景控制

完整目标 9 个。表中依次为成模、三边同时达标、三边加体积、再加双目中点到箱心斜距。遮挡和裁切各 1 个，单列为反例。只有灰度图和标称相机进入立体匹配，解析深度未参与此表。两档焦距、视场及地面实现不同。没有用 720p 实机标定。

|成像与方案|VGA /9|720p /9|两个反例的返回数，VGA、720p|
|---|---:|---:|---:|
|标准，原入口|5 / 1 / 1 / 1|5 / 1 / 0 / 0|1、1|
|标准，新提名，未复核|8 / 4 / 3 / 3|9 / 7 / 7 / 7|0、0|
|标准，新复核|8 / 4 / 3 / 3|8 / 6 / 6 / 6|0、0|
|叠加干扰，原入口|4 / 0 / 0 / 0|5 / 1 / 1 / 1|2、0|
|叠加干扰，新复核|6 / 2 / 2 / 2|4 / 1 / 0 / 0|0、0|

干扰为右眼采样源坐标 y+0.35 px、增益 0.92、亮度增加 4 个灰阶，再让左右图经标准差 0.62 px 的高斯模糊。最后加与标准条件相同的逐帧灰度噪声。干扰量是试验设计值。标准 720p 白箱有一次因缺侧面深度被否决，不能改成通过。标准批次按全部 11 个场景计，静置窗口齐备后的求解中位时间为 679 和 662 ms，不含立体匹配。此分支不能占用逐帧线程。

## 同一实拍组的两条入口

[独立入口](../field_profile/)没有候选可计分。另一条入口先用现有系统找到箱子，再只在该模型附近寻找轮廓，两者不能混在一起报成绩。已有 19 个模型的局部对照如下，均在原始 21 次实物与 6 次空场上评分，10 次有独立斜距。相机与标签只用于各自环节。

|处理|三边 /21|加体积 /21|斜距 /10|五项 /10|
|---|---:|---:|---:|---:|
|原单次 refine|9|4|2|2|
|沿棱搜索 5 px 一轮|5|2|1|1|
|再搜 3 px|7|3|1|1|
|通过附加检查才修改，共 4 次|9|4|1|1|
|固定方位的支撑线法|1|0|1|0|
|允许方位微调的支撑线法|2|0|1|0|

附加检查在三边上新增 1 例、损失 1 例，五项损失 1 例。此处不允许按个例挑选解。原精测保持默认。

```powershell
# 仅限带开发回放权限的机器。两种算法各用新运行名
foreach ($method in @('contour','silhouette')) {
    $run = 'check_' + (Get-Date -Format 'MMddHHmmss')
    $trial = "verification/v21_verify/$method/trial.py"
    python -B -X utf8 $trial $run
    if ($LASTEXITCODE -ne 0) { throw '预测失败' }
    $pin = (Get-FileHash ".sim_out/v21/$method/$run/predictions.json").Hash.ToLowerInvariant()
    python -s -B -X utf8 $trial $run $pin
    if ($LASTEXITCODE -ne 0) { throw '验签或评分失败' }
}
```

|本机校验|预测 SHA-256|评分 SHA-256|
|---|---|---|
|contour1|`3706e892444789c5b6e33527658dc1ed0abe69adafcb1bbebef528d7d282e109`|`3c9783889905c8119f91ecb83f07ad4139cf4d48a4e17515deaf944653c57145`|
|line1|`cf9211d1255f82cd1dcc775ebbd2fce75c40a6512eacf79369f890f76e76548e`|`0d7f17ee42f62e4903dd7f1af383755276d31ed5265e6e9768a305b07e111743`|
