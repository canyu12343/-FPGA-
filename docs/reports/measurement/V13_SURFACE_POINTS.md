# 从双目画面查到同一帧的 FPGA 实测点

2026 年 12 月 23 日，PG2L200H，VGA，E99 首轮定位对照。本文区分硬件报点、目标归属和箱体测量。前两者即使成立，也无法单独约束背面。

## 怎样在现场查一个点

1. 连接已标定 E99 后进入[OmniStereo.cmd live](../../../software/launchers/Open_Contest_Studio.cmd)。用 FPGA 点云页检查高亮点，按「片上定位」看两眼同一时刻的投影、相机坐标、帧号、Q6 和数据槽。没有满足条件的点就不显示该坐标。局部查看仅改变观察范围。
2. 固件每帧输出 1,599 组，每组 8 个位置。每 24 个像素最多选一个双轴通过的测距点。接收器检查整帧，主机重新检查所选记录的包序、像素、Q6、标志和定点除法，网页再次核对字节。点的 X/Y/Z 取自原始槽，单位步长 0.25 mm。这个步长不代表相机测距精度。
3. 完整箱体优先，其次是独立测得的可见矩形。几何只负责指定搜索区域，目标附近还要有本帧足够多的同层点。上级几何给出目标却没有合格点时，禁止跳到另一个目标。
4. 没有完整模型时，可单独标出左右边缘一致的立体前景，或经过双目光度、视差与多帧一致性检查的局部表面。其语义仅是“看到这块表面上的一个实测点”。连通域质心、表面点、面中心、箱体中心是四个量，不混用。告警不依赖主机分类。
5. 断流、标定变化、暗帧、时间戳突变、测量证据丢失均禁止重用旧坐标。异步版本每次最多存留一个定位任务，下次曝光必须重新验证。另有独立八帧建模任务。

## 功能仿真怎样与实物分开

[匹配输入](../optics/V12_CHALLENGE.md)的 40 个生成箱体各 16 帧，前 8 帧起步，另 8 帧独立曝光。24 组对照各 8 帧。先经匹配 RTL，后将结果送入从 E99 取出的[定位和坐标模块](../../../verification/v11_verify/tb_surface_replay.sv)。两个计算分支分别核验。共 104 组、832 帧、85,143,552 个 XYZ8 字节，含 10,483,040 个有效记录。668 帧报出连通域。此项验证功能与字节，不包含物理链路或全系统并发时序。

- 在 320 个起步正帧中，有 281 个发出第一候选，260 个质心投影落在物体上。192 个负例帧中有 96 个也有候选。直接宣称抓到箱子不成立。
- 8 帧后另做一次静止测量，可发布 17/40 个点，17 个的轴向深度误差都低于 1%。这个结果单列，不与实时逐帧读数相加。
- 下表中每种规则都按相同的 640 个正帧计算。误差由该点图像坐标对应射线与真实可见面的交点计算。覆盖按 40 个不同物体中至少一次命中统计。P95 仅对输出点有效。192 个反例中除了下列两种，其余未报点。

| 规则 | 报点帧 | 覆盖 | 误差小于 1% / 3% 的帧 | 轴向误差 P95 | 竖立薄片报点 | 遮挡报点 |
|---|---:|---:|---:|---:|---:|---:|
| 仅当前完整模型 | 115 | 19 | 107 / 114 | 1.27% | 0 | 0 |
| 可见单侧且时间一致 | 411 | 34 | 321 / 387 | 3.48% | 24 | 4 |
| 两侧都可见且时间一致 | 392 | 33 | 311 / 372 | 3.10% | 21 | 0 |
| 两侧加局部平面 | 392 | 33 | 311 / 372 | 3.10% | 22 | 0 |
| 异步提议晚两帧，逐帧复核 | 392 | 33 | 311 / 372 | 3.10% | 21 | 0 |

最后一项 392 个点都落在对应实物上，中位轴向误差 0.289%，最大 11.74%。21 个薄片读数来自真实存在但没有厚度的前景，作为箱体识别需计失败。两侧约束消除了这组遮挡误报。选择哪种模式不能只看点数。延迟两帧为预置实验条件，实际主机调度另测。

## 走廊开发组的交叉检查

历史 E97 实拍共 27 组，11 组旧开发、10 组尺量开发、6 组空场各 8 帧。按实际标定、原始视差和置信度复算新增轴标记，再回放 E99 的两个分支。216 帧有 2,480,990 个有效记录，211 帧有候选。采集时没有记录 E99 数据槽，所以下表是实拍输入与仿真输出。对照参照物为独立静止解的双眼投影，缺少逐像素实测三维真值。

| 同一批实拍 | 有点帧 / 168 | 有点组 / 21 | 落在双方参考投影内 | 空场报点帧 / 48 |
|---|---:|---:|---:|---:|
| 只用当前面 | 5 | 3 | 5 | 0 |
| 单侧和时间 | 44 | 10 | 44 | 0 |
| 双侧和时间 | 21 | 7 | 21 | 0 |
| 双侧加局部平面 | 26 | 8 | 26 | 0 |
| 异步晚两帧 | 25 | 7 | 25 | 0 |

每次都从冷启动开始，实拍后没有第九帧可用，不借第八帧解反向标前七帧。仅使用开发集，未打开封存实物或未见集。

## 硬件现场失败也记录

上午较早的[稳定可见面测量](../studio/V12_MORNING.md)在不同光照下没有持续复现。11 时 33 分的同步路径收到 3,763 个完整帧，2,312 次处理未报可见面或可靠点，新增检查中位 8.94 ms。11 时 50 分异步试验收 2,177 帧，漏 25 帧。传感器 30.016 Hz，整帧 29.714 Hz，主机分析 24.159 Hz。1,770 次处理仍未连续确认，局部检查中位 0.84 ms，异步搜索本身中位 35.97 ms。两个浏览器窗口依次试验，10 秒内分别 11.59 和 16.79 次更新每秒。两个窗口的联动核验都因没有目标点而失败。记录名为 `contest_20261223_113357_646948` 和 `contest_20261223_115054_403452`。不保存照片。

理想深度测试把 16 个反例的 9 个错误接受消到 0，20 个正例中 18 个保留完整面、另 2 个有局部点。这个结果只审查光学边界和时序逻辑。额外的接触面测试揭示从地面穿过物体的等视差带会污染轮廓，故异步原型用单独开关。测试阶段不将这批数据作为可靠体积结果。

## 复核

Windows x64 使用原工程的 Python、Node、Verilator 和本机编译器。先在本机编译并核查可选前景算子。源码对应的本机二进制摘要为 `159eec6c39400888c348d7c124d7f28d4c2195b120cf59ab27134b348d2965cc`。缺失时不会假装已启用。源码和输入封存相互校验，修改后需在新目录重跑对应的前序。

~~~powershell
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
python -s -B -X utf8 -c "import sys;sys.path.insert(0,'verification/v11_verify');import dev_pixels;from geometry_v11.studio import cargo_points;print(cargo_points.build())"
python -s -B -X utf8 verification/v11_verify/test_surface_slot.py
python -s -B -X utf8 verification/v11_verify/test_surface_stage.py
python -s -B -X utf8 verification/v11_verify/test_patch_witness.py
python -s -B -X utf8 verification/v11_verify/test_chart.py
python -s -B -X utf8 verification/v11_verify/test_survey.py
node verification/v11_verify/test_metric_wire.cjs
python -s -B -X utf8 verification/v11_verify/surface_audit.py metric_20261223_025546_003880 handling_20261223_044818_074139 surface_rtl_20261223_110755_743349.json --score surface_models_20261223_111745_870199.json
python -s -B -X utf8 verification/v11_verify/surface_union.py --rig metric_20261223_025546_003880 handling_20261223_044818_074139 surface_rtl_20261223_110755_743349.json surface_models_20261223_111745_870199.json c1a3d04aeab69a00a10142403b8fa371e23781dc9768aadbf4db0187c8100874
python -s -B -X utf8 verification/v11_verify/surface_union.py --field desk_rtl_20261223_113222_306368.json 91d67ddae99d77f258437c8188055215b45e3fc7014741ccbff1da13e5e2b4c9
python -s -B -X utf8 verification/v11_verify/survey_replay.py --field desk_rtl_20261223_113222_306368.json 91d67ddae99d77f258437c8188055215b45e3fc7014741ccbff1da13e5e2b4c9
python -s -B -X utf8 verification/v11_verify/survey_replay.py --rig metric_20261223_025546_003880 handling_20261223_044818_074139 surface_rtl_20261223_110755_743349.json surface_models_20261223_111745_870199.json c1a3d04aeab69a00a10142403b8fa371e23781dc9768aadbf4db0187c8100874
~~~

如需重建定位回放，在已经有 E99 工程和匹配数据的工作区运行。取本次实际生成的目录名替换下面的历史编号。现场浏览器检查使用本机独占 UDP，需先关闭其他接收实例，若无法报点脚本返回失败。

~~~powershell
powershell -File verification/v11_verify/build_surface.ps1 -Run cloud_20261223_035238_298828_s1
python -s -B -X utf8 verification/v11_verify/surface_frontiers.py surface_20261223_103647_633084 metric_20261223_025546_003880 handling_20261223_044818_074139
python -s -B -X utf8 verification/v11_verify/corridor_xyz.py --build surface_20261223_103647_633084
python -s -B -X utf8 verification/v11_verify/run_metric_page.py --seconds 10 --chart
~~~

| 本地数值文件 | SHA-256 |
|---|---|
| `surface_rtl_20261223_110755_743349.json` | `dbb5652c040d55a5d69ed54ad8620fbeb6d1f2f59d59719eb3cddad1c955c59e` |
| `surface_models_20261223_111745_870199.json` | `c1a3d04aeab69a00a10142403b8fa371e23781dc9768aadbf4db0187c8100874` |
| `surface_score_20261223_111746_548696.json` | `3b3925a3befa8a68fad48d8b1077c7c5b6f67d872b0a0d2195e429f55b42ca60` |
| `desk_rtl_20261223_113222_306368.json` | `91d67ddae99d77f258437c8188055215b45e3fc7014741ccbff1da13e5e2b4c9` |
| `union_decisions_20261223_112617_785937.json` | `19302bec6fe0451df57b95621d283a97636ba2bace598758315edb7e21931695` |
| `union_comparison_20261223_112618_342972.json` | `838823e33f74d24ed5caabd479050959988a911007b1fda89fb44659b8d15413` |
| `union_trials_20261223_113420_909051.json` | `c379312d8952e5403107c52008542ced77f7f3ddc3a58301313d0a8656fa9732` |
| `union_desk_20261223_113421_718522.json` | `376bd0cb8a9f9fd71c50113aa951d0979779c7e8d1e3a370229a3ad5af912792` |
| `survey_predictions_20261223_115411_274816.json` | `7c4987e4477df25ce80c7627f55e240d62d32d3141732bcb67e821ce2c79f122` |
| `survey_scores_20261223_115412_032265.json` | `75e30968aa8604473d2bd5c0805f086a27b63062147f437b11b9d8d91489a1df` |
| `survey_predictions_20261223_115540_816744.json` | `9895d9ad0bf39614698a37194650ecb0ad7eb86370dd6513aeca96726be7cc00` |
| `survey_scores_20261223_115541_431056.json` | `08cf52dc991c011d457b06ffe3c8339d979c5fbf4e296d4213aeeb1c8346e901` |
