# V9 外部训练样本到双目计量的迁移验证

**结论是保留 V7.1 默认工作站，继续把 V9 作为开发候选。** 仅用训练箱体比例和人工生成的相机观测，未使用新相机照片、mOSD test、Parcel3D validation 或合成盲测。这一轮没有可用于宣称 95% 通过率的证据。

## 输入边界

1. Parcel3D train 的 10 个箱体采用标注三边比例，将最大边缩至 150 mm。每个形状有四个距离和两个俯角，共 80 种摆放。每种摆放分别渲染印刷纸箱和低纹理白盒。两组理想 Q6 数组逐像素相同，因此纯视差对照只计 80 次。

2. 0.5 m 与 1 m 用 VGA 和假定 fx=586 px，2 m 与 3 m 用 720p 和假定 fx=1172 px。B=30.4 mm。视角为 17° 和 37°，另有随机偏航、偏心、主点差 0.1875 px、垂直偏差 ±0.1 px、左右增益差、面间明暗、4×4 面积采样、光学模糊、读出噪声和灰色 RGB565 量化。与真实传感器的畸变、曝光、色彩、锐化和运动仍有差异。

3. 单帧使用 160 对合成左右图。静态实验共 1,280 对，首对与前述单帧完全相同。相机、光照、姿态、纹理与曝光不变，仅重新采样读出噪声。先按眼做八帧算术平均，再经过 D96 Q6 的 AD-Census、SGM 和 ZNCC11 软件参考。不是 1,280 个独立场景，也不是 FPGA 实板帧率。

4. 计量器只接收左右图、视差、置信位和相机标定。理想视差只作另列的受控替换，真实边长、掩码与位姿只用于造数据和评分。长宽按水平长短边排序，高度垂直桌面，体积三边相乘。L/W/H/V 的绝对相对误差须同时严格低于 1% / 1.5% / 2% / 3%。拒测留在分母，误差分位数仅含有数值的样本。

生成条件（本机 `.sim_out/v9/pose_train/pack01/design.json`）　[逐例预测及拒测](../verification/board_test_kit/results_v9/transfer01/predictions.csv)　[支持面实测点云](V9_SUPPORT_TRANSFER.md)　[前一轮原始 OBJ 与单帧开发对照](V9_DEVELOPMENT_BENCHMARK.md)

## 先隔离深度误差

S 用三维长方体的进入面、离开面在逆深度域形成半空间约束，同时约束轮廓内外像素。只输入视差，不利用图像纹理。该方法只用于定位问题，不向界面发布测量。三次实验完整列出，第二次把量化阈值提前带入初值迭代后收敛性变差，第三次改在连续解附近作有限修正。

|输入和方法|总数|有数值|四项达标|放行 / 正确 / 错误|L / W / H / V 中位绝对误差 %|最大项 P90 %|
|---|---:|---:|---:|---:|---:|---:|
|[S1 理想 Q6 连续解](../verification/board_test_kit/results_v9/solid_s01_ideal/scenes.jsonl)|80|80|79|—|0.01 / 0.02 / 0.02 / 0.03|0.38|
|[S2 理想 Q6 全程区间](../verification/board_test_kit/results_v9/solid_s02_ideal/scenes.jsonl)|80|69|68|—|0.01 / 0.02 / 0.01 / 0.03|0.28|
|[S3 理想 Q6 末级区间](../verification/board_test_kit/results_v9/solid_s03_ideal/scenes.jsonl)|80|80|79|—|0.01 / 0.02 / 0.02 / 0.03|0.31|
|[S3 纸箱匹配 Q6](../verification/board_test_kit/results_v9/solid_s03_carton/scenes.jsonl)|80|38|0|—|5.45 / 9.72 / 9.59 / 15.54|58.79|
|[S3 白盒匹配 Q6](../verification/board_test_kit/results_v9/solid_s03_white/scenes.jsonl)|80|6|0|—|56.13 / 90.94 / 45.23 / 79.68|1644.47|

- 理想对照仍有遗漏。场景 39，3000 mm，真高 10.03 mm。四项有符号误差为 +0.172% / +0.072% / +2.913% / +3.163%。

同一几何模型换成真实匹配流程的合成视差后明显下降。错误来自匹配边界膨胀、失配、窄顶面可观察性和几何模型之间的共同作用。不能从理想输入的成绩推断硬件测量精度。

## 哪些像素值得信任

下表只用于事后评分。顶面和侧面来自渲染光线相交的面编号，外缘是到物体外侧距离不超过 5.5 像素的带状区域。原始有效需视差合法、raw_ok 置位、filled 清零。ZNCC 子集再要求精化位，后两项比率的分母均为整个区域。每场景先独立计算，再取中位数。误差列仅统计至少有 10 个可用像素的场景。

|材质|区域|处理|非空 / 可估误差场景|有效像素 %|误差 <0.10 px 占比 %|典型绝对误差 px|
|---|---|---|---:|---:|---:|---:|
|印刷纸箱|外缘|单帧原始有效|80 / 80|99.5|38.6|0.1385|
|印刷纸箱|外缘|单帧 ZNCC 子集|80 / 80|80.1|33.7|0.1246|
|印刷纸箱|外缘|8 帧均值后原始有效|80 / 80|99.8|44.0|0.1200|
|印刷纸箱|顶面内部|单帧原始有效|75 / 73|99.3|41.6|0.1205|
|印刷纸箱|顶面内部|单帧 ZNCC 子集|75 / 73|77.7|38.3|0.0992|
|印刷纸箱|顶面内部|8 帧均值后原始有效|75 / 73|100.0|50.8|0.0978|
|印刷纸箱|侧面内部|单帧原始有效|73 / 72|99.9|61.6|0.0752|
|印刷纸箱|侧面内部|单帧 ZNCC 子集|73 / 72|86.6|59.0|0.0703|
|印刷纸箱|侧面内部|8 帧均值后原始有效|73 / 72|100.0|82.2|0.0547|
|低纹理白盒|外缘|单帧原始有效|80 / 80|91.0|22.6|0.2343|
|低纹理白盒|外缘|单帧 ZNCC 子集|80 / 80|54.5|18.8|0.1424|
|低纹理白盒|外缘|8 帧均值后原始有效|80 / 80|97.6|29.4|0.1911|
|低纹理白盒|顶面内部|单帧原始有效|75 / 73|73.1|6.0|0.7245|
|低纹理白盒|顶面内部|单帧 ZNCC 子集|75 / 73|14.1|2.3|0.3496|
|低纹理白盒|顶面内部|8 帧均值后原始有效|75 / 73|87.9|13.1|0.4000|
|低纹理白盒|侧面内部|单帧原始有效|73 / 72|75.1|9.8|0.4129|
|低纹理白盒|侧面内部|单帧 ZNCC 子集|73 / 70|15.1|2.9|0.2686|
|低纹理白盒|侧面内部|8 帧均值后原始有效|73 / 72|93.4|22.5|0.2238|

## 参数与算法比较

- M 为无空桌的双目轮廓条带统计，求解六个刚体参数和模糊量。N 用多个可见面分别建模明暗，并加入视差残差。O 按当前可见面估计每条外边的对比度和空间协方差。N、O 共享 M 的提案，提案失败仍计失败。
- P 从桌面上投影轮廓的支撑函数直接联合初始化高度、旋转和水平尺寸，再用两眼的条带与顶面观测修正。它摆脱了用不稳定高度分位数初始化的依赖，但低对比度和印刷线会破坏初始轮廓。
- 数值通过与放行分开。放行栏依次给出允许显示、其中正确、其中错误的数量。拒测不能算通过。候选使用各自的内部诊断门槛，放行数不代表最终产品门禁。joint_H 没有可比的发布判定。

### 印刷纸箱

|输入和方法|总数|有数值|四项达标|放行 / 正确 / 错误|L / W / H / V 中位绝对误差 %|最大项 P90 %|
|---|---:|---:|---:|---:|---:|---:|
|[joint_H](../verification/board_test_kit/results_v9/paired_m01_carton/scenes.jsonl)|80|75|0|—|16.98 / 17.78 / 12.74 / 28.41|537.70|
|[V7 几何](../verification/board_test_kit/results_v9/paired_m01_carton/scenes.jsonl)|80|14|0|14 / 0 / 14|5.21 / 18.72 / 4.33 / 61.92|189.18|
|[M 单帧](../verification/board_test_kit/results_v9/paired_m01_carton/scenes.jsonl)|80|74|28|32 / 22 / 10|0.49 / 0.77 / 1.06 / 1.89|16.27|
|[M 八帧均值](../verification/board_test_kit/results_v9/burst_a01_carton/scenes.jsonl)|80|76|29|33 / 22 / 11|0.37 / 0.93 / 0.81 / 1.71|23.22|
|[N 分面](../verification/board_test_kit/results_v9/faces_n01_m_carton/scenes.jsonl)|80|63|11|41 / 9 / 32|0.64 / 1.85 / 1.95 / 2.37|11.07|
|[O 分面条带](../verification/board_test_kit/results_v9/facet_o01_carton/scenes.jsonl)|80|64|27|32 / 21 / 11|0.33 / 0.90 / 0.97 / 1.41|9.94|
|[P 透视初始化](../verification/board_test_kit/results_v9/projection_p02_carton/scenes.jsonl)|80|37|13|6 / 4 / 2|0.51 / 1.06 / 1.39 / 1.57|6.36|
|[P 八帧均值](../verification/board_test_kit/results_v9/burst_a01_carton/scenes.jsonl)|80|39|17|7 / 3 / 4|0.48 / 1.08 / 0.95 / 1.38|9.77|
|[M 理想 Q6](../verification/board_test_kit/results_v9/paired_m01_carton/scenes.jsonl)|80|73|38|27 / 24 / 3|0.36 / 0.45 / 0.51 / 0.66|32.52|
|[N 理想 Q6](../verification/board_test_kit/results_v9/faces_n01_ideal_carton/scenes.jsonl)|80|61|43|38 / 30 / 8|0.32 / 0.59 / 0.03 / 0.69|4.87|

### 低纹理白盒

|输入和方法|总数|有数值|四项达标|放行 / 正确 / 错误|L / W / H / V 中位绝对误差 %|最大项 P90 %|
|---|---:|---:|---:|---:|---:|---:|
|[joint_H](../verification/board_test_kit/results_v9/paired_m01_white/scenes.jsonl)|80|75|1|—|45.13 / 34.51 / 22.86 / 71.99|825.27|
|[V7 几何](../verification/board_test_kit/results_v9/paired_m01_white/scenes.jsonl)|80|4|0|4 / 0 / 4|65.59 / 32.52 / 9.04 / 130.02|852.19|
|[M 单帧](../verification/board_test_kit/results_v9/paired_m01_white/scenes.jsonl)|80|68|32|0 / 0 / 0|0.40 / 0.76 / 0.87 / 0.98|86.95|
|[M 八帧均值](../verification/board_test_kit/results_v9/burst_a01_white/scenes.jsonl)|80|78|39|2 / 2 / 0|0.27 / 0.45 / 0.71 / 1.08|12.41|
|[N 分面](../verification/board_test_kit/results_v9/faces_n01_m_white/scenes.jsonl)|80|51|36|0 / 0 / 0|0.19 / 0.35 / 0.37 / 0.68|2.87|
|[O 分面条带](../verification/board_test_kit/results_v9/facet_o01_white/scenes.jsonl)|80|52|35|0 / 0 / 0|0.18 / 0.40 / 0.45 / 0.62|4.05|
|[P 透视初始化](../verification/board_test_kit/results_v9/projection_p02_white/scenes.jsonl)|80|68|45|0 / 0 / 0|0.18 / 0.44 / 0.51 / 0.62|3.33|
|[P 八帧均值](../verification/board_test_kit/results_v9/burst_a01_white/scenes.jsonl)|80|68|43|3 / 2 / 1|0.20 / 0.38 / 0.52 / 0.78|3.35|
|[M 理想 Q6](../verification/board_test_kit/results_v9/paired_m01_white/scenes.jsonl)|80|80|59|50 / 44 / 6|0.18 / 0.23 / 0.42 / 0.50|5.44|
|[N 理想 Q6](../verification/board_test_kit/results_v9/faces_n01_ideal_white/scenes.jsonl)|80|79|69|71 / 64 / 7|0.12 / 0.17 / 0.05 / 0.29|2.93|

### 分距离检查

|输入|方法|0.5 m|1 m|2 m|3 m|同图相对 M 新转对 / 变错|
|---|---|---:|---:|---:|---:|---:|
|印刷纸箱|joint_H|0/20|0/20|0/20|0/20|0 / 28|
|印刷纸箱|v7|0/20|0/20|0/20|0/20|0 / 28|
|印刷纸箱|M|6/20|6/20|9/20|7/20|0 / 0|
|印刷纸箱|M8|7/20|7/20|8/20|7/20|3 / 2|
|印刷纸箱|N|1/20|4/20|2/20|4/20|2 / 19|
|印刷纸箱|O|5/20|4/20|9/20|9/20|3 / 4|
|印刷纸箱|P|1/20|2/20|5/20|5/20|5 / 20|
|印刷纸箱|P8|2/20|4/20|5/20|6/20|8 / 19|
|低纹理白盒|joint_H|0/20|0/20|0/20|1/20|1 / 32|
|低纹理白盒|v7|0/20|0/20|0/20|0/20|0 / 32|
|低纹理白盒|M|6/20|12/20|9/20|5/20|0 / 0|
|低纹理白盒|M8|8/20|11/20|12/20|8/20|11 / 4|
|低纹理白盒|N|5/20|13/20|9/20|9/20|9 / 5|
|低纹理白盒|O|6/20|12/20|10/20|7/20|6 / 3|
|低纹理白盒|P|10/20|11/20|15/20|9/20|18 / 5|
|低纹理白盒|P8|7/20|11/20|14/20|11/20|17 / 6|

### 原控制场景的迁移损失

沿用同一批训练箱体、较规则的姿态和原先的图像，检查新改法会不会破坏原来已能处理的样本。

|输入和方法|总数|有数值|四项达标|放行 / 正确 / 错误|L / W / H / V 中位绝对误差 %|最大项 P90 %|
|---|---:|---:|---:|---:|---:|---:|
|[M 周期纹理 720p](../verification/board_test_kit/results_v9/paired_m01_texture/scenes.jsonl)|40|40|37|36 / 36 / 0|0.25 / 0.49 / 0.14 / 0.63|2.32|
|[N 周期纹理 720p](../verification/board_test_kit/results_v9/faces_n01_m_texture/scenes.jsonl)|40|40|28|26 / 21 / 5|0.50 / 0.98 / 0.21 / 1.13|5.83|
|[O 周期纹理 720p](../verification/board_test_kit/results_v9/facet_o01_texture/scenes.jsonl)|40|40|37|36 / 36 / 0|0.23 / 0.42 / 0.14 / 0.56|2.27|
|[P 周期纹理 720p](../verification/board_test_kit/results_v9/projection_p02_texture/scenes.jsonl)|40|31|27|8 / 8 / 0|0.28 / 0.27 / 0.16 / 0.61|3.04|
|[M 非周期纸面 720p](../verification/board_test_kit/results_v9/paired_m01_photo/scenes.jsonl)|40|40|32|23 / 22 / 1|0.21 / 0.44 / 0.90 / 0.73|4.75|
|[N 非周期纸面 720p](../verification/board_test_kit/results_v9/faces_n01_m_photo/scenes.jsonl)|40|40|21|29 / 20 / 9|0.35 / 0.60 / 1.04 / 1.27|11.00|
|[O 非周期纸面 720p](../verification/board_test_kit/results_v9/facet_o01_photo/scenes.jsonl)|40|40|30|22 / 21 / 1|0.21 / 0.48 / 0.71 / 0.75|5.11|
|[P 非周期纸面 720p](../verification/board_test_kit/results_v9/projection_p02_photo/scenes.jsonl)|40|37|24|20 / 17 / 3|0.21 / 0.40 / 1.00 / 1.09|8.19|
|[M 周期纹理 VGA](../verification/board_test_kit/results_v9/paired_m01_near_vga/scenes.jsonl)|40|40|34|27 / 27 / 0|0.13 / 0.28 / 0.08 / 0.47|1.80|
|[N 周期纹理 VGA](../verification/board_test_kit/results_v9/faces_n01_m_near_vga/scenes.jsonl)|40|40|29|16 / 10 / 6|0.28 / 0.42 / 0.11 / 0.58|3.41|
|[O 周期纹理 VGA](../verification/board_test_kit/results_v9/facet_o01_near_vga/scenes.jsonl)|40|39|35|27 / 27 / 0|0.14 / 0.27 / 0.09 / 0.47|1.15|
|[P 周期纹理 VGA](../verification/board_test_kit/results_v9/projection_p02_near_vga/scenes.jsonl)|40|14|11|0 / 0 / 0|0.13 / 0.17 / 0.16 / 0.78|1.70|

## 后续取舍

不把分面、透视初始化或 8 帧平均作为无条件替代。低纹理物体即使有清晰轮廓，也可能缺少独立顶面视差。边缘项给出的数字只作诊断，不能因看起来合理就放行。先用下周同一台相机的开发包检验标定、支撑面、顶面置信度和拒测比例。盲测保持隔离。

已复核 2,480 条逐例预测及 3,200 项单帧区域统计。预先固定的两个旧合成种子结果仍以 [V7 原报告](V7_EXTERNAL_AND_REAL_BENCHMARK.md) 为准，未重新跑盲测。

~~~powershell
python -s -B -X utf8 verification/v9_verify/report_pose.py --check
~~~
