# OmniStereo-PG200 v4 验收结论与 v5 极限性能架构方案

2026-12-16 · PG2L200H-6 FBB676 · PDS 2025.2 build 211867 · 评审决策版

**结论：v4 算法外壳有条件通过，整机不签收。v5 主攻 1280×720、D96、五路径、Q6、三点 11×11 ZNCC 精化和双目轮廓回投。** 首发 30 对/秒，独立挑战 60 对/秒。VGA 完整五图保留作赛场回退。九成以上的平均覆盖率、单一时钟 Fmax 和一张漂亮深度图都不能替代每帧四项尺寸验收。

本轮在 `verification/v5_audit` 和 `.sim_out/v5_audit` 独立实现测试与实验。没有改生产 RTL、原三套探针或 `01_code`，没有连接串口或烧录。下文的“实测”区分读到的 PDS 原始报告、独立仿真、Python 合成场景、重新运行的扩大版综合。所有 v5 新 RTL 的预算均须再经过 PDS。本文按团队指定的 0.5/1/2/3 m 四门槛判定，L、W、H、V **每一项**均严格小于 1/1.5/2/3%，拒测计失败。

## 1　独立签收单

评分是本次工程判断，每项 10 分，按该项范围给分。任一阻断缺陷未解除均不能宣称整机通过。

|项目|分|实证与处理|
|---|---:|---|
|v4 PnR 和多角报告真实性|9|工程完整跑到 report_timing 用时 15m20s。主要数据可查，两种资源口径不能混用|
|100 MHz 时序|5|Fast、Hold、脉宽通过。Slow 仍有 1969 个端点失败，100 MHz 未签核|
|fused 算术、中值与 B0b|9|128 个比较交换单元、15 层、u7 和 B0b 均存在。D32 向量通过，缺 D96 全幅 RTL 比对|
|帧准入|6|拒收重叠整帧解决尾部截断。没有外部 ready、排队、超时恢复或 CCL 完成信用|
|RLE-CCL|4|面积和频率收益真实。255 标签死循环和 FIFO 静默丢统计已复现，必须先修|
|Remap|5|正常整行提交成立。短行会读出上一帧数据，缺碰撞保护与贯穿有效掩码|
|基线和扣桌|5|VGA 顶层常数正确，运行使能固定为 0，主回归仍用旧常数，PC 默认另有一套|
|双摄翻转与曝光|5|正常虚拟从机通过，右目完全不应答仍显示锁定，串口工程未切换|
|PC 理想几何|9|原 oracle 浮点和 Q6 四距离均过，个别数字与摘要不同。仅证明该箱体和姿态|
|PC 真实匹配仿真|4|原 blind 仅 1/4 过。小箱 3 m 只报长度会掩盖宽高失败|
|只读清单|10|列出的 5 项 SHA-256 全匹配。现有 615 文件，其余 610 个无历史清单可供追溯。新增 [本轮 615 项只读快照](../verification/v5_audit/baseline_snapshot.sha256) 供后续差分|

### 1.1 原始报告，统一分母

原始时序 RTR（本机 `.sim_out/pds_v4_verify/prj_tasks/pnr_1/report_timing/championship_synth_wrap.rtr`） 第 23、37–55、84–100、129、136–201 行，资源 ROR（本机 `.sim_out/pds_v4_verify/prj_tasks/pnr_1/place_route/championship_synth_wrap.ror`） 第 29–57、94–109 行，综合 SNR（本机 `.sim_out/pds_v4_verify/prj_tasks/syn_1/synthesize/championship_synth_wrap.snr`） 第 97–112、139、149 行。[行号摘录与哈希](../verification/v5_audit/evidence.txt)。

|同阶段指标|v3|v4|判断|
|---|---:|---:|---|
|综合层次 LUT / FF|66938 / 25016|48600 / 23981|v4 综合估频 79.8594 MHz|
|布线层次逻辑 LUT / FF|70142 / 25016|48746 / 23981|30.50% / 7.50%，摘要对应此行|
|布线器件 LUT / FF 占位|71344 / 25366|50196 / 24284|31.41% / 7.60%，与 v3 同口径净少 21148 LUT，约 29.64%|
|布线 u_ccl LUT / FF|11559 / 6845|3203 / 2647|−72.29% / −61.33%，另用 5.5 DRM、8 APM。11471 是 v3 综合值|
|布线 u_sgm_fused LUT / FF|45346 / 7876|31503 / 10412|v3 的 41987 是综合值。v4 91 DRM|
|Slow Fmax|58.0788|78.7030 MHz|+35.51%，周期 12.706 ns|
|100 MHz Slow WNS / TNS|−7.218 / −45483.723|−2.706 / −979.645 ns|TNS 绝对值减 97.85%，失败 1969/91627|

- CLMA/CLMS 逻辑 37265+11481，常量 566+139，旁路 500+245，物理合计 38331+11865。FF 占位 18130+6154。LUT as Memory 确为 0，CLMS 上另有 11865 个 LUT 占位。剩余物理 LUT 109604、FF 295316。按用户 75% 上限，LUT 还能增加 **69654**。131×36K+19×18K=140.5 eq，物理 142/415，80% 上限是 **332 grid**，v4 后可再用 **190 grid**。APM 47/740，目标带 222–518，扣现有后最多再用 471。
- Slow/Fast Hold +0.101/+0.065 ns，脉宽 +4.040/+4.345 ns，Fast Setup +2.497 ns。报告写明 `Some Constraints Violated`。首路径 fwd_buf_0 CLKB→r_min_reg_copy，18 层，DRM QB 网名 b1b_entry，符合输出寄存被吸收的现象。增加同名流水不保证隔断。报告只列部分路径，不能推断 1969 个端点同因。
- `flow.log` 中 Adm-4096 为 0，Adm-4097 为 33 条，Sdm-2010 一条涉及 lbl_inited，约束检查 31 条 warning。分别核实 RAM 读写地址和映射结果，告警本身不能直接认定功能错误。外壳只约束 clk_core=10 ns，LFSR 输入，未接 DVP、DDR、完整 MAC 或视频输出 PHY。此轮复核了历史 v4 PnR，另外独立跑了 720p 综合，未重新跑 v4 布线。

### 1.2 原样复跑和新增故障注入

[回归日志](../verification/v5_audit/rtl.log) · [附加反例原始输出](../verification/v5_audit/directed.log) · [38 个生产文件的 lint](../verification/v5_audit/lint.log)。Icarus 在沙箱内异常退出，改在沙箱外执行通过。生产 RTL 合并编译 `-g2001 -Wall -tnull` 退出 0，产生 53 条 warning。相机 TB 在 `live_uart_dual/sim`，含 join_none，需 `-g2012`。原 run_rtl.ps1 的七行输出吻合预期，但部分只打印观测值，且包含旧 subpixel 模块，不能据进程退出 0 认定覆盖新主链。

|复现点|输入与本次观察|必须改动|
|---|---|---|
|`hardware/fpga_core/sgm_5path_wta_fused.v:108–129,345–365,586–603,1185+`|1536/1536，raw/med 0 错，invalid 324/210。P1=8、C≤63、P2≤44 时 L≤107、m≤63、L+8≤115，u7 成立|保留 Q4 等价开关。P1/P2 或成本增大时重做位宽证明|
|`hardware/fpga_sys/tb_frame_admit_v4.v:81–96`|发两帧只收一帧，再等待 8W+400 后发第三帧，累计 3072/3072。测试读的是 fill|`stereo_vision_top.v:296–335` 的 done 仅看 post_v 计数。用 frame_ready/valid、独立 descriptor、各分支 done、短帧 watchdog 和 drop_reason。禁止把整帧拒收计成无丢帧|
|`tb_stereo_vision_top.v:64–66`|1536 个深度零错，bbox=(27,6)…(48,17)，Z=1378。实际覆盖 FX=320、FB_MM_Q4=307200|新增 B30 绝对尺度 TB。VGA Q4 输入 180，Z 应为 1562.67 mm，取整误差≤1 mm。FX=586、FB=281280 已进入 top 默认。`:387–388` 的 cfg_plane_en 和系数全绑 0，需接双缓冲参数。PC CLI 1172–1173 行仍为 320/60|
|`ccl_3d_locator.v:246,765–769`|512×16 单行 254 个孤岛 1271 拍完成，255/256 卡 mst=13，12000 拍中回卷 45 次|pick_k 扩 9 位，比较 ≤{1'b0,max_alloc_lbl}，只取低 8 位寻址。临时副本 255 标签 1273 拍完成。256 时仍 ov=1、found=1，必须抑制 found/obj_valid 和历史更新|
|`:116,133,347–389,482–538`|240 条垂直细线×16 行，期望面积 3840，内部累计 2547，满 2586 拍，overflow=0。Top4 面积甚至仍正确|1 run/4 拍小于最坏到达 1/2。两 FIFO 满时现有 if 无 else。加粘滞错误、面积守恒、整帧作废，提升消费带宽。ST_W 实为 164，非 192。771 拍只对四目标向量有效|
|`remap_bilinear.v:66–85`|8×4 先全写 55，下一帧首行只写 3 点、提前 EOL，查询 (5,0) 竟得 rect_valid=1、55|只有 x=W−1 且 EOL 才提交，提前或缺失即 poison，首列覆盖同槽同拍禁读。top 289–294 失效填黑须另带有效位，不能只把左右 valid 相与|
|`ov5640_dual_init_sync.v:123–189`|正常两眼 47/01、3503=03、各 3 次组控制。断开 CAM2 SDA 应答后 cam2_ok=0、组写入 0，ae_locked 仍为 1|每笔检查 NACK/timeout，失败撤销两眼 valid。400 ms 定时不证明 AE 已稳定。先两眼 hold/end，再在共同目标帧前 launch，读回 5 字节并验生效帧。组提交只保证单设备事务|

**CCL 连通性与过载须分别验收。** 父指针确实改为迭代查根。保留 4 连通，加入并秩和路径减半、每次 find 上界与循环检测。统计流水改为 C0 取 run/地址，C1 取 BRAM 与旁路，C2 加和，C3 提交，达到 II≤2，最近两笔同标签写回转发。eq_fifo 不能只在 EOF 消费又假定足够深，扫描期并行 union 或单独支持溢出背压。对所有分量验证 sum(N)=前景计数、sumX/Y/D 和 Top4。资源不足允许明确拒测，禁止继续发布有偏结果。Q6 D96 全幅 sumD 最大 921600×6080=5603328000，至少 u33，统计字加宽至 165，建议物理打包 180 位，除法分母同步扩位。

## 2　性能优先的实测选择

### 2.1 原三套探针

[oracle](../verification/v5_audit/oracle_probe.txt) · [blind](../verification/v5_audit/blind_probe.txt) · [short_baseline](../verification/v5_audit/short_baseline.txt)。均直接调用原文件。下列四元组顺序为 L/W/H/V 的绝对百分误差。

|距离|Float oracle|Q6 oracle，实跑值|VGA D64 Q4 实际匹配盲测|
|---|---|---|---|
|0.5 m|0.204/0.243/0.004/0.034|0.199/0.245/0.005/0.040|0.455/0.695/0.013/0.223 ✓|
|1 m|0.010/0.302/0.012/0.280|0.040/0.272/0.007/0.225|0.468/3.346/1.275/1.550 ×|
|2 m|0.090/0.357/0.013/0.253|0.106/0.629/0.024/0.498|2.745/0.642/14.599/16.410 ×|
|3 m|0.159/0.252/0.007/0.085|0.032/1.444/0.242/1.166|59.283/77.753/234.743/69.678 ×|

报告 Q6 的各分量与复跑有偏差，过线结论相同，浮点 1 m 宽 0.302% 未严格小于报告写的 0.30%。short_baseline 使用 fx=900、ROI、stride=2。130×85×60 小箱 med 为 2.67/39.20/28.57%，380×250×180 大箱 raw 为 8.21/2.22/22.45%。仅长度或宽度改善属实。150.58% 为历史引用，本轮未恢复旧代码重跑。工作站 SVD 实际乘 sqrt(w)，w=1/Z² 属经验降权；若视差方差恒定，轴向逆方差约随 1/Z⁴，平面距离还依赖法向。现有拟合不能以理想输入反推真实误差已根除。


### 2.2 新增实验，哪些算力真正换到了精度

固定开发组 A：180×120×80 mm，yaw 28°，正常光，seed 2026。使用原 `honest_blind_benchmark.render_blind_pair` 相同场景，30 mm、fx=586×W/640、中心主点、无视差偏移。各分辨率重新渲染，非图片放大。960/720 水平视场相同是假设，16:9 垂直视场有变化。模型无真实镜头 MTF、rolling shutter、标定残差和反光，不能作为实拍成绩。GT 只供渲染与评分。MAE 为全图有效视差平均绝对误差，带纹理的桌面占多数；测量不能由该数单独推断。

新增 `sweep.py` 用 Numba 实现与原模型相同的 C、5 向、WTA、LRC 和修剪中值。用 `python -s` 选择系统 NumPy 1.26.4/Numba 0.60，随后导入 cv2。原三探针仍用默认 Python。D32/64/96/128 的 17×145 随机带水平移位测试均逐元素比对 S5、raw、med 通过，[校验记录](../verification/v5_audit/check.txt)。VGA Q4 四组与原 blind 一致至报告舍入精度。Q6 传给旧 PC 接口使用浮点 Q4 单位并保留 FFFF，避免二次量化。

下表每格为 **MAE px / max(L,W,H,V) %**，也就是任一分量最坏值。横向比较应固定分辨率。全部逐边数据见 [分辨率/Q4/Q6](../verification/v5_audit/base.csv)、[D128/路径/代价](../verification/v5_audit/more.csv)、[双边与 ZNCC](../verification/v5_audit/patch.csv)、[时域](../verification/v5_audit/temporal.csv)、[新几何与定点](../verification/v5_audit/fixed.csv)。

|变体|0.5 m|1 m|2 m|3 m|过线|
|---|---|---|---|---|---:|
|VGA D64 Q4|.1450 / .695|.0956 / 3.346|.1145 / 16.410|.1554 / 234.743|1/4|
|VGA D64 Q6|.1442 / .685|.0948 / 3.789|.1142 / 拒测|.1554 / 297.197|1/4|
|960 D96 Q6|.1844 / .847|.0998 / 2.776|.0918 / 12.791|.1078 / 拒测|1/4|
|720 D96 Q4|.2116 / .897|.1110 / 1.740|.0902 / 10.930|.0944 / 8.437|1/4|
|720 D96 Q6，以下增量的基准|.2101 / .901|.1107 / 1.780|.0894 / 11.065|.0938 / 3.211|1/4|
|改 D128|.2091 / .859|.1107 / 1.793|.0894 / 11.065|.0938 / 3.211|1/4|
|改八向 SGM|.1706 / .481|.0985 / .852|.0878 / 11.534|.0926 / 5.149|2/4|
|改水平二阶差分 AD|.2218 / .901|.1107 / 1.949|.0880 / 11.377|.0951 / 8.021|1/4|
|3×3 交叉双边|.2070 / .880|.1094 / 1.989|.0887 / 11.095|.0932 / 3.747|1/4|
|16 帧门控视差均值|.1961 / .816|.1071 / 1.795|.0880 / 11.549|.0930 / 4.398|1/4|
|7×7 log-ZNCC，旧几何|.2291 / .870|.0864 / 1.908|.0492 / 2.101|.0492 / 9.994|1/4|
|11×11 log-ZNCC，旧几何|.1829 / .766|.0583 / 3.186|.0312 / 8.947|.0324 / 3.855|1/4|
|只改新几何|.2101 / .260|.1107 / .086|.0894 / 11.605|.0938 / 拒测|2/4|
|**11×11 定点精化 + 新几何**|**.1829 / .058**|**.0583 / .188**|**.0312 / .172**|**.0324 / .311**|**4/4**|

**关键因果。** 720p D96 Q6 → 11×11 定点三点精化，MAE 在 1/2/3 m 分别降约 47.3/65.1/65.4%。仅改深度时旧几何仍会把侧面和边缘误当顶面。新几何先取内区稳健高度，再沿双目外轮廓找尺寸，避免将噪声最大的边缘点直接投影到三维。两者联合才使开发组过线。第二最佳的八向不值得先占用整帧代价存储；它仍是弱纹理对照。扩大 D 只为近距和遮挡余量。

|距离|720 D96 Q6 原 L/W/H/V %|本次定点+新几何 L/W/H/V %|960 D96 同方案最差 %|
|---|---|---|---:|
|0.5 m|.267/.901/.058/.690|.0019/.0155/.0580/.0444|.0659|
|1 m|.566/1.780/.410/.789|.0143/.1813/.0074/.1882|.1985|
|2 m|.810/7.756/11.065/3.390|.0057/.1376/.0289/.1721|.8109|
|3 m|1.044/3.097/3.211/.828|.3113/.2544/.1189/.0629|6.3576|

**对过拟合的约束。** A 用于探索轮廓、角度和先验，不能称外部盲测。锁定算法后另取 B=9301/12°/180×120×80/正常，C=3215/42°/210×135×90/正常，D=8507/67°/160×105×70/亮光，E=4227/25°/180×120×80/暗光，每组四距离。先测试浮点版，再对同批作整数移植回归，两次均 13/16，不能合并成 26 个独立通过。[浮点完整记录](../verification/v5_audit/validation.csv) · [定点与 960 对照](../verification/v5_audit/verify_fixed.csv)。

- 按距离 4/4、4/4、3/4、2/4。D 3 m 长 3.2878%；E 2 m 长 3.166%、体积 4.1464%；E 3 m 长 3.3107%、宽 3.4537%。三个失败样本高度已全过，当前最高价值工作是稳住**暗光和斜视轮廓**。
- [追加静态实验](../verification/v5_audit/static_input.csv) 在 D、E 的 2/3 m 固定几何纹理，只改变左右传感器噪声，先做八帧 Y 平均再匹配。D 3 m 最差 0.4234%，E 3 m 最差 0.8575%，E 2 m 仍有 L=3.0919%、V=3.3406%。这是已见失败集的对照，未通过独立验收。后端 16 帧平均仅在首帧有效且 ΔY≤8、Δd≤24/64 时取样，3 m MAE .09377→.09302；固定纹理的系统偏差不随 √N 消失。
- 当前新几何面向可见、落桌、有直边和平顶的单个箱子。既不保证透明/任意异形的实体体积，也不保证所有暗场过线。`planes.py`、`outline.py` 是离线原型，仍需低支持、裁切、边缘缺失、并排箱与假阳性的拒测逻辑。禁止将 A 的精度写进实物规格书。

## 3　新增 PDS 证据和算力投放表

**本次额外跑了 720p D96 综合，直接放大已触碰硬约束。** 用 [scale.ps1](../verification/v5_audit/scale.ps1) 只在临时目录改 wrapper 的尺寸、D、焦距、主点、阈值，保留 BUF_ROWS=64、原 Q4、同文件列表和 100 MHz 约束。PDS 综合用时 8m10s，独立 SNR（本机 `.sim_out/v5_audit/scale720/prj_tasks/syn_1/synthesize/championship_synth_wrap.snr`） 的层次表为 **65248 L、30509 F、359 R、47 A**，映射摘要 65175 L，LUT as RAM=0。估频 77.7001 MHz，WNS −2.870 ns，TNS −737.468 ns，1927 端点失败。比 VGA v4 **同口径综合** 多 16648 L、6528 F、218.5 R、0 A，估频下降 2.1593 MHz。未在这次综合里加入 v5 精化，也未运行扩大版 PnR。不能从它外推 60 FPS 实板。

[网表 RAM 分解](../verification/v5_audit/ram_map.txt) 显示 fused 43847 L、13664 F、266.5 R，其中 fwd_buf 实占 **161×36K**，三个垂直状态各 32 R，其余 9.5 R。左右 remap 各 32 R。全壳 359 eq 已超过 332 grid 至少 27 块。直接拿 VGA 的闲置容量作预算会使精化链无法落地。

表中 L/F 为 LUT/FF，R 为 DRM36K 等效预算，A 为 APM。实测与预留分列，预留是设计上限或结构估计；没有综合/布线证据的 MHz 均标待测，新增逻辑的精度只可引用其对应实验。

|计算投入|L / F 增量或上限|R / A|可量化收益或淘汰线|时序证据|
|---|---|---|---|---|
|720 D96 Q4 对 VGA D64 Q4，实测|+16648 / +6528|+218.5 / 0|3 m MAE .15544→.09437，2 m 高误差 14.599→10.930%|综合 −2.1593 MHz|
|单行 fwd 交替覆盖，保持全部 D96、五方向|预留 +1500 / +3200|目标 −80 / 0|给新功能腾出可布线容量，Q4 必须 0 错|新增地址旁路，待测|
|反馈拆分、归约、Q6、置信|+5k / +20k|≤4 / 0–6|Q4→Q6 单项 3 m V 8.437→.828%，1 m W 略退。时序至少补回 2.706 ns 的 VGA 慢角差额|95/100 MHz 为目标，未实测|
|11×11 三点定点 ZNCC，II=1|+20–30k / +30–65k|12–20 / 约 381–400|3 m MAE −.06134 px，2 m −.05819 px，计算量 363 乘/像素，仅相关项|目标 100 MHz，单独与合体均跑|
|平面残差、亮度/视差置信、过载检测|+2–5k / +3–7k|2–5 / 2–8|消除静默错误，输出一致性优先，几何比照第 2 节|待测|
|3×3 双边显示支路|+1–2k / +2k|2–4 / 9–12|3 m 最差误差变差，计量默认关，边界串色降 ≥50% 才发布|待测|
|八帧双眼静态前融合和运动门|+1–2k / +2k|2–4 / 0–4，另计 DDR|暗光 3 m 最差 3.454→.858%，暗光 2 m 仍失败|待测|
|主机新几何与轮廓|0 / 0|0 / 0|对照仅改几何和联合版。端到端测量 P95 须实测，不承诺每帧运行|不改变 FPGA 时钟|
|真实 DDR、MAC、CDC、显示、标定备用表|为其留 12–18k / 20–40k|至少留 25–40 / 0–15|实板 30 对/秒先过，再谈 60|必须以真实 top 重测|

**交付预算**。119850 L、332 grid 是硬门槛。推荐分配 65.3k 原壳 + 1.5k 单行 + 5k 反馈/Q6 + 23k 精化 + 4k 平面/保护 + 2k 静态 + 15k 外设 ≈115.8k，显示双边按剩余开启；算术单元预计 430–490 A。原壳单行后约 279 R，仅余 53。例 4+16+3+3+27=53 R，已无碎片余量。**必须再争取 ≥16 R 裕量**，优先用真实标定逐行垂直覆盖证明 remap 64→32 可行，或让 DDR 逐条带预取，绝不直接砍缓存导致缺行。目标总量 ≤315 eq，最终按 grid 签收。若越限，先降低静态支路常驻带宽、分档复用算子，再切 960 模式，保留全精度标定与合法性检查。


## 4　从定点真值到可布线实现

### 4.1 同一坐标系、同一帧、同一量纲

- 新建 `verification/sim_python/stereo_v5_golden.py`，按 `v5_audit/sweep.py` 的 cost/paths/refine/trim 和 `fixed.py` 的 lg/corr 逐级导出小图全量、整图分行 CRC 和抽样窗口。原 `verification/sim_python/stereo_golden.py`、`contest_benchmark.py` 与三探针冻结，新增独立入口 `verification/sim_python/contest_v5.py`。VGA/D64、960/D96、720/D96 设三个构建档，FRAC=4/6。fx 假设分别 586、879、1172，FB_MM_Q6 为 1125120、1687680、2250240，常数至少 u22。旧 Q4 阈值不能当 Q6。实机载入标定 P1/P2、有效 ROI、B、左右主点、映射哈希和翻转，不得依赖固定缩放。
- 深度 `Z=fx·B/[d−(cxL−cxR)]`。720p 在 0.5/1/2/3 m 的视差为 70.32/35.16/17.58/11.72 px。距相机 420 mm 的顶面约 83.71 px，D96 在有效最大 95 时最近约 370 mm，留 2 px 保护后约 378 mm。更近或标定后超界才启 D128。3 m 的 80 mm 轴向高度只产生约 0.321 px 差，若高度误差限 2.4 mm，局部差分偏差预算约 **0.0094 px**，半个 Q6 已 0.00781 px。必须依赖多点稳健统计、亚像素系统偏差校准和独立轮廓。单像素 0.032 px MAE 不能证明高度合格。
- `hardware/fpga_sys/stereo_vision_top.v` 中帧描述符带 frame_id32、时间戳64、cfg_epoch16、calib_id32、模式、尺寸、FRAC、曝光状态。每像素 ready/valid、sof/eol、x/y 各 u12、rect_ok_L/R、Y_L/R u8，输出 q u16、conf u8、raw_ok/med_ok/refined/filled。仅 fire 推进坐标，内部在途数据用 elastic 或全局 CE 一致冻结，SOF 只在握手时生效。用同地址旁路或禁止碰撞，不依赖推断的 read-first。对传感器接异步 FIFO 和帧槽，不能把 ready 硬接回摄像头。双帧槽维护 FREE→WRITE→READY→READ→FREE 和消费者引用计数，SOF 锁存参数，尾部全到齐后提交；压满整对丢并计数。CCL、网络可独立报错，记录采集/准入/完成/发布四个计数，拒绝重复帧凑 FPS。
- `hardware/fpga_core/remap_bilinear.v` 增加 slot_epoch、连续列计数、四邻域命中与写穿冲突检测。`ad_census7_omni.v` 对两个 7×7 支持域、x≥d 和边界做有效传播，非法候选禁赢，整窗无候选输出无效。采用“兼容”和“严格”两个模式，严格模式须重新生成黄金结果。保留 v4 的水平梯度项，匹配代价为 Census 距离截 32 + 水平梯度差右移 2 截 15 + 灰度差右移 4。新代价可选梯度归一或局部 MAD，只在冻结留出改善时替换。

### 4.2 首先把五向反馈从 12.706 ns 拉回 10 ns

1. 新建 `hardware/fpga_core/fwd_line_swap_v5.v` 取代 fused 双行。每点 96×(6+9)+8=1448 bit。行 y 的顺扫第 i 个 token 用偶行地址 i、奇行 W−1−i；此地址对应上行列 W−1−i。T 拍同步读上行，T+1 拍写本行，读数据和反扫坐标绑定。首行禁发上行，末行补 W 次反扫读且禁写。行尾最后地址恰是下行首地址，命中 pending 写时直接转发并屏蔽物理读，或插一拍排空。对暂停、末行、复位、无行隙和轮转 epoch 验证单次读写与像素守恒。反扫调度由 s1 fire 驱动，不能沿用原独立延时启停。
2. 新建 `hardware/fpga_core/sgm_feedback_v5.v`，左右横向各一套，D96 分 12 簇×8，复制 P2、m、valid，跨簇只传相邻 lane。先在 DRM 外加可追踪的 fabric FF，检查实际起点。H0 用已配对的 prev 和 m 更新 L=C+min(prev[d],prev[d±1]+8,m+P2)−m，并行算每簇最小值或分组预比较；H1 完成剩余归约，锁存 m 和 L 后下一点才可进入。中间加法 u8，结果 u7。每行首点直接 L=C。竖直三向独立流水，跨行存 min(L−m,44) u6，禁止用旧 m。默认 **II=2**，两拍都是真实单周期路径，不能靠 multicycle 掩盖。
3. 冲 II=1 时独立实现同一递推的等价形式。每周期从已寄存 L 并行形成全局 m 和局部 h=min(Ld,Ld±1+8)，把 min(h,m+P2)−m 与预取 C 合并，查实际归约布线和高扇出。尝试每组复制归约树末级、固定邻近 APM/DRM 列分区。若归约回路仍超时，保留 II=2 的 30 档，不能随意给单流反馈插拍。S4≤428 用 u9，S5≤535 用 u10。WTA 采用 4 路分层流水，保留低 d 优先、second 排除 |Δd|≤1、左右一致 ≤1、差距≥4。右视图同代价体反向寻优属于近似 LRC，另报遮挡区坏点。
4. `hardware/fpga_core/sgm_5path_wta_fused.v` 参数化 FRAC，a,b 为最佳两邻居，m0 为最佳成本，g=max(a,b)−m0。g>0 时加 sign(a−b)×floor((32|a−b|+floor(g/2))/g)，边界或零分母取整数，Q4 模式系数 8。保留 128 CAS，5–6 有效取上中位，≥7 取 (前+2中+后+2)>>2。FFFF 一律无效。中心无效但邻域补出时显式记 filled，先复现本次 med 模式，再单列严格 raw_ok 的覆盖率与误差。不要把补点当独立高置信测量。

### 4.3 主要 APM 投资，按 [fixed.py](../verification/v5_audit/fixed.py) 实现

- `hardware/fpga_core/zncc11_refine_v5.v` 输入 med_q6、两个**校正后** Y8、有效掩码和坐标。灰度从 remap 分支延迟，按 frame_id/y/x 对齐中值中心；11 行窗口需未来 5 行，计算已存在的 SGM、中值和反扫延迟后只补差。若 Y 延迟更长，按行缓存 q。禁止仅按固定时钟对齐有气泡的流。上下左右尾部发齐原图数量。
- d=(q+32)>>6，FFFF、d≤0、x−d≤5、x<6、x≥W−6、y<5、y≥H−5 旁路。右图取 d−1,d,d+1，d=95 时允许取原图 96 偏移邻点，未扩充 WTA。左侧 11×11，右侧 11×13 共用。右列保留至少 108 列历史，按列号模 16 分组，各选 1 列再 16 路旋转对齐 13 列，分层寄存，避免 143 个独立 96:1 选择器。校正无效另打低置信。用行和、列和复用平方与一次矩，三个点积 363 个 u8×u8，每层寄存并按簇相加。若布线过密，II=2 版将 363 项分 182+181，两相累加，实测对照 363 路版。
- ΣY u15，ΣY²、ΣLR u23。V=121ΣY²−(ΣY)² 为 u30，K=121ΣLR−ΣLΣR 为 s31。乘减先扩位。`hardware/fpga_core/log2_q16_v5.v` 对正数取 e=floor(log2 x)，frac=((x<<16)>>e)−65536，左移前扩至至少 46 位，j=frac>>8。ROM[j]=round(65536·log2(1+j/256))，257×u17。lg=(e<<16)+ROM[j]+((ΔROM·frac[7:0]+128)>>8)，复制 7 路或分时。T=max(−566484,2lgK−lgVL−lgVR) 用 s24 Q16，非正数直接取下限。
- T0≥−81460、T0≥max(T−,T+)、den=2T0−T−−T+>1891 才精化。输出 64d+floor((64(T+−T−)+den)/(2den))。分子用 s32，结果偏移 ±32；负值须向负无穷取整，不能直接 Verilog 有符号除法。其余沿用 med，标记原因。置信先输出 valid/LRC/uniq/纹理/峰曲率/精化/补点/边界 8 个标志，未校准前不称概率。定点与浮点在 A 近距约 0.35927% 像素不同，最差 60 码，故 RTL **只对整数真值做 0 码差**，浮点作为精度对照。


### 4.4 把能流式处理的计量搬到 FPGA

1. `hardware/fpga_core/plane_gate_v5.v` 用空桌标定在矫正坐标拟合 q_plane=ax+by+c，a,b,c 按 Q6 码再带 16 个小数位，用 s32、行起点和列累加器 s48，帧首锁存双银行、置信与版本。res=q−q_plane 有符号，门限按深度和空桌 MAD 标定。由 `hardware/fpga_core/ccl_3d_locator.v` 处理全幅有效前景，输出 area、bbox、Σx/y/d、peak 与过载原因。平面残差只是分割量。真实高度由 H=d_plane+n·ray·Z 计算，若上板增加倒数 LUT+一次牛顿和乘法，先对 0.4–3.5 m 网格验算与双精度差≤0.1 mm，超限仍回传原 q。PC 需检查 FPGA ROI 与全幅 8 连通参考的召回，4 连通分裂不能裁掉有效边。
2. 在 `software/host_pc/workstation_3d.py` 的 FrameReceiver._loop、disparity_q4_to_pointcloud、_run_measure、main 处增加独立 Q6 API、参数包校验与同帧配对，旧 API 结果保持原样。新建 `software/host_pc/metrology_v5.py`。以 [planes.fit](../verification/v5_audit/planes.py) 和 [outline.edgefit](../verification/v5_audit/outline.py) 作为首版可执行规格，摄像机参数由标定传入。RANSAC 300 次拟合归一桌面并统一法向；高度场 9×9 σ=2，负尾 MAD×1.4826 估噪，门槛 max(12 mm,3.5σ)。组件距离变换 >0.42 峰值、有效≥40 点取高度中位数。>0.68H 内区投至高度平面，沿 minAreaRect 主轴 1–99% 分位跨度除 0.98 初始化。邻域 ±2° 每 0.2°，双眼分别按可见面选择近底边或远顶边，约 1/8 像素扫描，截断梯度均值加同向差分均值绝对值，σ=1.7 平滑并扣位置先验。四边共享角度，不输入箱子规格。
3. 暗光剩余风险优先做**轮廓定位**。对照当前整数差分取峰，尝试两眼独立光度归一、法向双线性采样、三点峰插值、边线分段稳健拟合和跨眼可见性加权。打印每条边的峰次比、两眼交点残差及裁边标志。分离顶面高度误差与轮廓误差，按 2 m 暗光 L、V 同时 <2% 才晋级，随后换新种子。透明、遮挡、桌面不足、峰歧义、近共线射线给拒测原因。多物体逐簇处理。非箱状只报包围盒或按桌面网格积分的可见高度体积，并标注假设。
4. `hardware/fpga_sys/static_pair_accum_v5.v` 对静止双眼各做 Σ8Y u11，舍入 (sum+4)>>3，DDR 每像素每眼 16 bit，双目累加一页 3.6864 MB，读改写 720p30 约 221.184 MB/s，另计采集、重映射、显示和包读写。先做不重叠八帧，30 Hz 下 3.75 组/s，首尾相隔 233 ms，不能标注 30 次独立精测/s。16×16 块 SAD、左右时间偏差、曝光突变、cfg_epoch/丢帧任一超限即清空重启，门限依空场标定。动景用单帧，禁止拖影。双边/孔填补只进预览。若保留视差域时滤，重做边界、运动和假影消融。

## 5　真板、带宽与交付顺序

|档位|有效 Mpix/s|D96 十亿候选/s|100 MHz II=2，纯计算 ms/帧|可交付条件|
|---|---:|---:|---:|---|
|960×540@30 / 60|15.552 / 31.104|1.493 / 2.986|10.368|II=2 在 95 MHz、有效利用率 75% 可供 35.625 Mpix/s|
|1280×720@30 / 60|27.648 / 55.296|2.654 / 5.308|18.432|30 可用 II=2。60 连 100 MHz II=2 的理论峰值都不够，须 II=1 或等效并行|

每候选五条路径，720p30 需约 13.27 G 次路径更新/s，精化点积约 10.04 G 乘/s。75% 是预算，按有效输出/(总拍/II) 实测，包含消隐、尾部、背压与排队。100 MHz、720p30 每帧预算 3333333 拍，60 为 1666666 拍。单报引擎吞吐、显示刷新或重复上帧均不合格。

**现在有 COM9**。`hardware/pds_board_vga64/live_uart_dual/rtl/dual_ov5640_uart_top.v` 仍实例化旧 init，`software/host_pc/dual_ov5640_serial.py` 的 rotate180=True。接入修复后的 v4 ROM 和同步器、包版本与 flip_hw，PC 仅在旧流软件旋转，重新标定方向与左右次序。在旧固件即可先抓 100 对，记录 CRC、左右帧号、亮度直方图、饱和率、纹理、垂直残差、静态噪声与运动偏差。新固件复拍同物同光，加入曝光读回、VSYNC 起始时间戳和行计数。现有 skew_ms 是捕获结束差，锁曝光无法证明同步曝光。建议双眼固定 ROI 灰度均值差相对均值 ≤5%，静态八帧平坦区时间标准差较单帧降 ≥40%，报告运动残影。仅为建议门槛，未实拍。当前 4×4 下采样 160×120 双灰、38418 字节/对，921600 8N2 约 2.18 对/s。可加 VGA 原始双目 ROI 或 DDR 冻结单对分块慢读，VGA 双灰约 7.33 秒/对，不能用预览证明米级精度。

**棋盘格与高速链路到位**。在各模式和最终安装姿态分别标定，保留校验图、原始角点、极线残差分布、水平零偏和距离尺。目标留出角点垂直残差 P95≤0.2 px，水平偏差独立测，3 m 高度差分单独验证。相机 RGB565 8 bit 总线每眼 720p30/60 至少 55.296/110.592 MHz 的有效字节时钟，另需消隐。当前 VGA 约 56 MHz 的配置不能直接复用。按真实传感器模式读回 PLL/HTS/VTS 和像素格式，查实板布线与 PCLK 捕获余量，双眼独立时钟用异步 FIFO。`hardware/pds_board_vga64/live_uart_dual/pds/live_uart_dual.fdc` 中跨域例外逐条复审，限定同步器首级、Gray 指针约束、I/O 延时与复位释放，禁大范围 false path。硬件没有共同触发时必须量化动态偏差；达不到的模式只列为离线回放。

**网络按线上字节签收**。新 `hardware/fpga_sys/udp_v5_framer.v` 与 `software/host_pc/udp_v5.py` 按行切片，单片数据≤1280 B。LE 22 B 头按 magic16、ver8、type8、frame32、epoch16、row16、offset16、len16、width16、height16、frac8、flags8，尾 CRC16 共 24 B。加以太网前导/IFG/MAC/FCS/IP/UDP 共 66 B，按 90 B/片，无 VLAN、无 IP 分片。每帧另发时间戳/标定摘要，参数未知不发布。各图面按行独立切包，片数逐面向上取整相加。CRC 覆盖头和有效载荷，缓存按 frame/epoch 分离，冲突重片、超时、缺片丢整组，LUT 只写影子页，全表 CRC 和尺寸一致后 SOF 提交。旧包继续兼容。

|内容|每行片数|线上 Mbps|决策|
|---|---:|---:|---|
|VGA30 四灰图+D16，各平面单独分包|5|494.208|保底全功能|
|960×540 双 Y8+D16 @30|4|544.320|完整三图逐帧测量|
|960×540 单 Y8+D16 @30 / 60|3|408.240 / 816.480|60 超建议 800，显示优先或减少网络帧|
|720p 单 Y8+D16 @30 / 60|3|710.208 / 1420.416|60 全传超千兆|
|720p 双 Y8+D16 或 RGB565+D16 @30|4|946.944|不作为默认长稳档|
|720p 双 Y8+D16 @20|4|631.296|每秒最多 20 套同帧双眼计量输入|
|720p 左 Y8+D16 @30，右 Y8 @10|3+每三帧 1|789.120|每秒最多 10 套同帧双眼，绝不配旧右图|

HDMI 用异步显示缓冲+帧号叠字，720p60 刷新若输入 30 必须显示重复数。优先本地全速，网络每三帧送右目，或先只提取有裕量的双眼轮廓 ROI 并实测最坏流量。单个 UDP 成帧器不含完整 MAC/PHY。若板级 DDR、网口、显示链未实际接通，分别列阻断，不许用外壳 PnR 或离线吞吐替代。


## 6　分阶段验收和复跑入口

**P0，先让错误可见。** 保留 v4 的同版重放，新增 `hardware/fpga_core/tb_ccl_v5.sv`、`hardware/fpga_core/tb_remap_v5.sv`、`hardware/fpga_sys/tb_contract_v5.sv`、`hardware/pds_board_vga64/live_uart_dual/sim/tb_sync_fault_v5.sv`。`verification/v5_verify/run.ps1` 按工程清单编译生产 Verilog-2001，TB 用 -g2012，发现 FAIL、超时、未知输出或缺结束标记直接非零退出。全部重现第 1 节问题后再修。标签 254/255 必须精确完成，256 有界完成并明确失效，240 条纹必须 3840，全前景 720p、桥接长链、跨行蛇形、同标签背靠背、eq_fifo>512 均无静默丢失。随机停顿与短行、缺帧、首尾相撞、SOF 与 cfg 提交同拍、双目 NACK 必测。1000 帧无故障压力下无错误和丢帧，故障测试每次错因均可追踪。

**P1，先定功能再定频率。** 新增 `hardware/fpga_core/tb_fwd_swap_v5.sv`、`hardware/fpga_core/tb_zncc_v5.sv`、`hardware/fpga_sys/tb_stereo_v5.sv`。随机 D32/64/96/128，常值、斜坡、边界、相同最小值、饱和、零方差、阈值±1、负除法取整，和至少一整帧 960、720 逐点比较 q、掩码、数量、坐标、同步信号，0 差。先冻结兼容模式，再做严格掩码与置信门。A 四档 MAE ≤0.19/0.061/0.034/0.035 px，med 有效率≥93/96/97/98%，四个尺寸量全过。另报 raw 有效率、箱体内部/边界 3 px/遮挡/桌面分区误差、Bad1 和拒测。B–E 不得回退，转发布前须补齐 16/16，再由独立脚本生成未见种子、箱体、偏航、光照、亚像素相位、主点残差、极线误差和运动集，冻结代码和配置后运行。每距离≥100 个独立场景，单帧和静态分表，逐距离联合通过率≥95%，拒测和 NaN 均按失败计。另列无箱误报率和多物体召回率。建议作为队内门槛，非官方评分规则。

**PnR 逐项实测账本。** 以 `.sim_out/pds_v4_verify/verify_v4.tcl` 为模板，新建 `hardware/pds_championship/build_v5.tcl`、`hardware/pds_championship/championship_v5.fdc`、`hardware/pds_championship/championship_v5_wrap.v`。每档独立目录，按 v4、P0、放大 Q4、单行、反馈、Q6、ZNCC、平面、静态、板级依次开关，保证输出可观察，避免综合删除。对于已超预算档，记录综合并注明未布线。按相同器件、约束和种子比较净增量，另存最坏 WNS、TNS、hold、MPW、慢角端点 top 50 和跨时钟例外。每档先 seed 2，全功能再 1/2/3，至少两个种子满足目标，保留失败记录。流程为 compile → synthesize -ads -fanout_guide 32 → dev_map → place -gplace_seed N → route → route_optimize → report_timing。每个目录保留 .snr/.ror/.rtr、flow.log、设计与约束哈希。核实综合或布局时 APM 实际映射、RAM 预测与网表差、Adm-4096=0，其他 RAM/约束警告逐项销账。100 MHz 用 10 ns，95 MHz 降档独立用 10.526 ns 重跑。所有角 setup/hold/MPW WNS≥0，TNS=0，无未解释的未约束有效路径。不得把综合估频、外壳 Fmax 或理想增量填入实板结果。

**P2，实板签收。** 新建 `hardware/pds_board_vga64/rtl/stereo_board_v5.v`、`hardware/pds_board_vga64/stereo_board_v5.fdc`，接入真实采集、DDR、MAC 和显示 IP，按实际板卡和引脚落实。用同一构建脚本的 board 目标单独跑上述全流程。`software/host_pc/accept_v5.py` 记录连续 30 分钟的输入、配对、完成、CRC、丢包、重复、丢帧、温度、曝光、总线峰值、P50/P95/P99 延时和每秒成功测量次数。720p30 需至少 54000 个不同帧对，60 档 108000 对，按实际时长验平均帧率和零丢失；允许按已声明协议计划抽送右图，另报完整组数。实物每距离≥3 种物体×3 姿态×3 光照×10 次重新放置，量具真值独立封存。按距离报 L/W/H/V 偏差、标准差、P95、最大值和联合过线率，拒测计失败。目标同上述 95%，任何未测项明示未测。答辩展示同帧双眼、灰度、视差、精化残差、桌面剔除、盲测结果和实时计数器，清楚标注 FPGA、PC 和离线部分。

### 本轮实际复跑方式

以下均从 D:\FPGA 运行，脚本与输出在 [审计目录](../verification/v5_audit/)。PowerShell 每个 ps1 单独启动，避免脚本更改父进程路径。原 RTL 脚本内含 run_rtl.ps1 和四个 TB。directed 的负向用例预期打印 FAIL，需对照第 1 节看具体字段。Python 后续实验依赖前序缓存，请以相同顺序执行；csv 在本次由 stdout 保存。check_evidence.py 检查归档 CSV、门槛、带宽和文档链接，并不替代重跑。

```powershell
Set-Location D:\FPGA
powershell -NoProfile -ExecutionPolicy Bypass -File verification/v5_audit/rerun.ps1
powershell -NoProfile -ExecutionPolicy Bypass -File verification/v5_audit/directed.ps1
powershell -NoProfile -ExecutionPolicy Bypass -File verification/v5_audit/lint.ps1
python -B verification/v4_audit/oracle_probe.py
python -B verification/v4_audit/blind_probe.py
python -B verification/arch_review/short_baseline.py
python -s -B -u verification/v5_audit/sweep.py check
python -s -B -u verification/v5_audit/sweep.py base
python -s -B -u verification/v5_audit/sweep.py more
python -s -B -u verification/v5_audit/extras.py patch
python -s -B -u verification/v5_audit/extras.py temporal
python -s -B -u verification/v5_audit/planes.py
python -s -B -u verification/v5_audit/validate.py
python -s -B -u verification/v5_audit/fixed.py
python -s -B -u verification/v5_audit/verify_fixed.py
python -s -B -u verification/v5_audit/static_input.py
powershell -NoProfile -ExecutionPolicy Bypass -File verification/v5_audit/evidence.ps1
python -B verification/v5_audit/check_evidence.py
```

[放大版综合脚本](../verification/v5_audit/scale.ps1) 单独运行 `powershell -NoProfile -ExecutionPolicy Bypass -File verification/v5_audit/scale.ps1`。它使用固定的 `.sim_out/v5_audit/scale720` 临时工程，重跑请先归档现有原始结果并换空目录。它只负责综合，须检查 stdout.log、SNR 和工具结束状态。最终实测后再生成 `docs/PDS_V5_PERFORMANCE_REPORT.md`，包括版本、复现命令、失败矩阵、资源精度实测增量、PDS 链接、实板数据、未达标原因及回退 bitstream 标识。


