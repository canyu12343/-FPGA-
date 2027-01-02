# 30 mm 双目虚拟机位

[项目进度](../../../docs/V21_PROGRESS.md) · [射线渲染器](../virtual_rig/) · [扫描线立体参考](../scanline/)

这个试验回答一个可单独检验的问题。同一只合成箱子用完全相同的左右灰度图时，换成有缺损的视差后，几何求解会损失多少。

- [camera.py](camera.py) 固定 11 个姿态。9 个完整目标，另有遮挡和出画各一个，均保留。参数在运行前给生成器。求解入口只接收 8 对帧、内参与基线。每只眼每次曝光加入独立灰度噪声，标准差 1.25 个灰阶。没有真实文件输入或图像落盘。
- 640×480 取焦距 613.25 px，1280×720 取 1060 px，水平主点差设成 0。两档均为设计值，视场也不同，不宜把两列差值全部归因于分辨率。基线 30.185 mm。85 mm 仅作对照，不能移植到现场。
- 热启动缓存不跨组复用。[trial.py](trial.py) 在 VGA 调用原单次自动获取与复核，在 HD 调用原 HD 研究入口。计时从八次曝光齐备后起，含首建和几何检查，不含渲染、匹配参考、采集或发布。两套入口都没有现场授权。
- 每行先固定预测，再用生成器提供的实际几何计算误差。三边按底部长、底部短、竖直高，距离用双目中点至箱心。四组严格门槛依次为 1%、1.5%、2%、3%。`volume` 列指三边与体积全部达标。拒测留在分母，负例只计是否误建模。遮挡物本身也可能是长方体，此时输出模型不能说明识别对了指定目标。

## 从仓库根目录运行

Windows x64，Python、NumPy、OpenCV、psutil、工程原有的 MinGW 编译工具。处理器与 DLL 要求见[构建说明](../scanline/README.md)。单进程、单线程，每组检查空闲内存与本进程峰值。建议每次只跑一条。CPU 上一次 720p 立体参考需要近一秒，一组有八次曝光。下列命令没有 PDS 步骤。

```powershell
python -B -X utf8 -c "import sys; sys.path.insert(0,'software/host_pc'); from geometry_v11.optics import native; print(native.build())"
python -B -X utf8 verification/v21_verify/scanline/build.py
python -B -X utf8 verification/v21_verify/virtual_rig/test_virtual_rig.py
python -B -X utf8 verification/v21_verify/scanline/test_scanline.py
python -B -X utf8 verification/v21_verify/pg200/test_contract.py
python -B -X utf8 verification/v21_verify/pg200/trial.py stereo --width 640 --one
```

去掉 `--one` 跑完整一档，再去掉 `--width 640` 顺序跑两档。把 `stereo` 换成 `ideal` 或 `scatter` 切换对照。末行统计不含另外两个反例的精度，但保留反例返回模型数。`--long-control` 单独选择 85 mm。

|输入|计算 Q6 的方式|受限条件|
|---|---|---|
|ideal|渲染器解析深度量化，去掉半遮挡和 D96 外的样本|剩余全部标为强可信，偏乐观|
|scatter|在解析深度上叠加八帧共用的空间残差场，标准差 0.16 px，另加逐帧噪声和缺口|人为压力条件，未用实拍拟合|
|stereo|左右图送入 C++ 五路径与 ZNCC11，返回自身的 Q6 与可信度|无真值掩码输入，不含真实镜头标定失配与传输丢包|

## 第一次对照

9 组完整样本不构成泛化精度评估。结果用于定位缺陷。

|基线和输入|VGA 成模 / 三边 / 四项 / 五项|HD 成模 / 三边 / 四项 / 五项|VGA、HD 分别在 2 反例中的返回数|
|---|---|---|---|
|30.185 mm，ideal|7 / 2 / 2 / 2|6 / 3 / 2 / 2|1、0|
|30.185 mm，scatter|4 / 1 / 1 / 1|4 / 2 / 2 / 2|1、1|
|30.185 mm，stereo|5 / 1 / 1 / 1|5 / 1 / 0 / 0|1、1|
|85 mm，ideal|4 / 1 / 1 / 1|2 / 2 / 1 / 1|0、0|

在短基线 stereo 里，两档都对 162 号遮挡场景返回了约短 23% 的距离，说明很可能选到了前面的遮挡块。VGA 的 133 号薄箱，估计宽度大 38.94%，箱心距离只差 0.47%。先处理目标归属和轮廓，再比较分辨率。长基线会让近处更容易超出 D96。例如 85 mm、1060 px 在光轴深度 500 mm 处约需要 180 px 视差。
