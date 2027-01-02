# 用双目亮度检验距离误差

[合成验证](../face_phase/) · [算法](../../../software/host_pc/geometry_v11/v21/range_phase/) · [项目进度](../../../docs/V21_PROGRESS.md)

同一面上多个像素块可能共享偏置。从左右图内部纹理求原模型相对双目的水平偏差，每个可信面只有一票。以双目中点为原点，比较保持尺寸只移动箱心、整体放缩、两个面同向才采用共同位移三种做法。投影跨面、角点 Q6 变化超限或原始几何复核不支持时不改原模型。预先固定各个分支，不看标签选择动作。

|E97 公开开发组|改变模型 /19|三边 /21|加体积 /21|箱心距离 /10|五项 /10|
|---|---:|---:|---:|---:|---:|
|原单次|0|9|4|2|2|
|仅移动箱心|16|9|4|1|1|
|整体放缩|16|5|3|1|0|
|同向约束|1|9|4|2|2|

整体放缩新增 2 个四项合格，同时丢 3 个。三边有 4 个原合格退步，五项原有的 2 个均丢失。各方法 6 组空场误报都为零。实拍结果仅评估把光度信息转为量值修正的代价，无法标注每一处纹理的真实亚像素偏移。保留原单次入口。

```powershell
python -B -X utf8 verification/v21_verify/face_phase/test_face_phase.py
python -B -X utf8 verification/v21_verify/range_phase/test_range.py

# 下面仅用于本机已经获准的开发集，预测和评分必须分开
$run = 'phase_' + (Get-Date -Format 'MMddHHmmss')
python -B -X utf8 verification/v21_verify/range_phase/trial.py $run
if ($LASTEXITCODE -ne 0) { throw '未封存预测' }
$hash = (Get-FileHash ".sim_out/v21/range_phase/$run/predictions.json").Hash.ToLowerInvariant()
python -s -B -X utf8 verification/v21_verify/range_phase/trial.py $run $hash
```

|phase1 本机核对|SHA-256|
|---|---|
|预测|`0195f05ac542106d638bcac887edf72fe58a405bd27a57ffa25127a12ea1894e`|
|评分|`37f65e6f0f2df9b09ba96f2df264d0848e05da320e8a090f09552575c4ec8b3c`|
