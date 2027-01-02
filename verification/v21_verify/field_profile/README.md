# 不传初始框，单独检查自动建模

[上级结果](../../../docs/V21_PROGRESS.md) · [光学对照](../pg200/CONTOUR.md) · [推理入口](../../../software/host_pc/geometry_v11/v21/assess/)

[trial.py](trial.py) 给每个算法同样的八对 E97 开发帧和相机内参。算法看不到上一次的检测框、物体标识、真实摆位、场景类型和距离。旧版预测单独存做参照，不作为候选补位。候选和通过复核的模型单独计数。模型一经复核不得替换角点。27 组均用独立进程复核预测封签后才评分，空场另计。没有实拍权限的机器只运行 [test_optics.py](../pg200/test_optics.py)。

```powershell
$run = 'field_' + (Get-Date -Format 'MMddHHmmss')
python -B -X utf8 verification/v21_verify/field_profile/trial.py $run
if ($LASTEXITCODE -ne 0) { throw '预测中止' }
$hash = (Get-FileHash ".sim_out/v21/field_profile/$run/predictions.json").Hash.ToLowerInvariant()
python -s -B -X utf8 verification/v21_verify/field_profile/trial.py $run $hash
```

## 首次实拍回放 solo1

- 多个前景 13 组，初始跨度或视差不一致 8 组，缺乏可用轮廓 2 组，没有落在支撑面上的候选 2 组，轮廓不连续 1 组，轮廓和三维冲突 1 组。原因合计 27，含 6 个空场。
- 独立提名及复核均为 0/21。空场误报 0/6，此时没有判别价值。未返回模型不计算中位误差。旧版成模 19/21、三边 9/21、五项 2/10。新分支不进工作站。
- 稀疏度分析与计分独立。把相邻视差接近的高出地面点做二维闭合，按面积取至多八个连通块。即使事后从这些块里选与旧版投影最相近的一个，19 个已有模型的外接矩形交并比中位也仅约 0.29，超过 0.70 的只有 2 个。旧版投影并非人工真值，这个检查只能说明简单连通假设不适用。
- 全部窗口单次计算 P50 360 ms、P90 601 ms，包含提前终止。任务提交内存峰值 149.12 MiB。

|本地文件用途|SHA-256|
|---|---|
|预测| `72e99f40bec02f5b054a139287dee0a79669b19ce47c00926e0a4ae7f680c35f` |
|评分| `34d5f6f5a3b6473a7265fb5944dbf1a1af736d2414ec605a9a27be79c7e4ce0e` |
