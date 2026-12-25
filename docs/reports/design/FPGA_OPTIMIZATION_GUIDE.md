# PG2L200H 极致性能压榨与“吊炸天”展示效果优化指南（`FPGA_OPTIMIZATION_GUIDE.md`）

- **文档定位：** 本指南专为后续交接给 **Neon 模型 / FPGA 冲冠优化阶段** 编写，用于在基础四任务与 Contract 1–3 稳定跑通之后，极限压榨 **紫光同创 `PG2L200H-6IFBB676`** 片上算力，并将系统实际测量精度、帧率上限与现场视觉展示冲击力拉满。
- **硬件算力家底（依据 [MES2L676-200HP 硬件手册](file:///D:/FPGA/04_%E7%A1%AC%E4%BB%B6%E8%B5%84%E6%96%99/MES2L676-200HP%E7%A1%AC%E4%BB%B6%E4%BD%BF%E7%94%A8%E6%89%8B%E5%86%8C_v1.2.pdf)）：**
  - `159,800` 个 LUT6 / `319,600` 个寄存器（FF）
  - **`415` 块 36K BRAM**（合计 `14,940 Kbit`，折合 `830` 个 18K 块）
  - **`740` 个 APM**（25×18 硬核乘法累加单元）
  - 双片 32-bit DDR3（共 `1 GB`，理论峰值带宽远高于单路 VGA/720P 视觉需求）

---

## 一、 核心设计原则：为什么现在还没发挥出 200K FPGA 的 10% 实力？

当前 [01_code](file:///D:/FPGA/01_code) 仅占用约 `50 MHz` 主频、`DMAX=32` 的最简 Census；而新构建的 [fpga_core](file:///D:/FPGA/fpga_core) 与 [fpga_sys](file:///D:/FPGA/fpga_sys) 完成了**“逻辑正确的 Verilog-2001 参考骨架”**。但当我们要直接打 **720P@30fps（或 VGA@60fps）+ 128 级 4 路径 SGM + 零丢包千兆网 + 满屏 HUD** 时，如果直接把未折叠的 `IMG_W=1280, DMAX=128` 综合上板，会撞上两个经典墙：
1. **未流水化的组合大归约树**：如 `census5_box_64` 的 5×5×DMAX 求和、SGM 路径的 `128 -> 1` `argmin` 若写成单周期组合循环，Fmax 会跌到 `25~35 MHz` 无法收敛到 `100~150 MHz`；
2. **未压缩的大位宽 SGM 行缓存**：若 3 条跨行路径直接按 `128 × 7b` 在 `1280` 宽下全展开，单帧行存将突破 3.4 Mbit；若用位宽折叠 + BRAM 打包优化，BRAM 占用可直接腰斩以上。

> **Neon 优化总纲：所有模块在保持 [PROJECT_PLAN.md](file:///D:/FPGA/docs/PROJECT_PLAN.md) §3 三大契约接口完全不变的前提下，围绕 `125~150 MHz` 流水线打拍、BRAM 极致折叠、APM 零浪费接管、HDMI/PC 视觉工业级 HUD 展开压榨！**

---

## 二、 FPGA 核心算法核五大极限压榨方向（`fpga_core/`）

### 方向 1：SGM 流水线树形打拍 + 位宽极限压缩（冲击 `1280×720@30fps + 128 级 @ 150 MHz`）
- **改造目标文件：** [sgm_4path.v](file:///D:/FPGA/fpga_core/sgm_4path.v)、[ad_census7.v](file:///D:/FPGA/fpga_core/ad_census7.v)、[subpixel_lrc_med.v](file:///D:/FPGA/fpga_core/subpixel_lrc_med.v)
- **具体优化指令：**
  1. **128 级比较树 4 级流水化：** 将 `sgm_step_vec` 内的 `min_d(prev_v[0..127])` 以及 `subpixel_lrc_med` 的 `wta_min_c` 从单拍 `for` 循环拆成 **4 级平衡 4 叉寄存器流水线（`128 -> 32 -> 8 -> 2 -> 1`）**。注意 0° 水平路径 `cur_l_w` 存在 1 像素反馈环（`x` 依赖 `x-1`），因此将 **0° 水平路径与 45°/90°/135° 三条垂直相关路径解耦**：
     - 三条跨行路径（45°/90°/135°）只依赖上一行 `y-1`，可任意深打 `4~6` 级流水线跑满 `150 MHz`；
     - 0° 水平路径改用 **双像素交织 / 半并行或 `prev_min` 近似上一像素预测（或单级组合最小树仅在 4-bit 粗粒度缩减后 2 拍闭环）**，从而彻底消除关键路径！
  2. **路径代价 `Lr` 6-bit 极致封包：** 将 AD-Census 融合代价从 6-bit 压到 5-bit（`0..31`：`cen/2 + ad/8`），`P1=4, P2_BASE=24, P2_MIN=6`，使每条路径 `Lr ∈ [0..55]` 严格装入 **`6-bit`**。
     - `1280` 宽 × `128` 视差 × `6 bit` = 每行 `983 Kbit`（3 条跨行路径总计仅需 ~`82` 块 36K BRAM，只占 PG2L200H `415` 块的 **19.7%**！）。
  3. **显式例化真双口 BRAM 模板（Zero `Sdm-2010`）：** 将 `ul_row / u_row / ur_row / lb_*` 全部拆成“Port A 只写、Port B 只读”的标准综合模板，加 `(* syn_ramstyle = "block_ram" *)` 属性，避免 PDS 将大数组综合成海量 LUTRAM 导致布线拥塞。

### 方向 2：把 `740` 个闲置 APM（DSP）全部吃干榨净 —— `remap_bilinear` + 实时坐标投影硬件化
- **改造目标文件：** [remap_bilinear.v](file:///D:/FPGA/fpga_core/remap_bilinear.v) + 新增 `grid_lut_interp.v` + [ccl_3d_locator.v](file:///D:/FPGA/fpga_core/ccl_3d_locator.v)
- **具体优化指令：**
  1. **前端接入 `grid_lut_interp.v`（16×16 压缩网格片上实时展开）：** 占用 `8` 个 APM 实现 `(16-fx)*(16-fy)*G00 + ...` 4 点双线性坐标插值，将 DDR3 中的 `29.8 KB`（720P）双目 LUT 预加载进片内 `8` 块 36K BRAM 缓存，**零 DDR3 随机读取带宽**直接吐出 `1 px/clk` 的 `Q12.4` 坐标流给 `remap_bilinear`！
  2. **接管 `ccl_3d_locator.v` 帧尾除法器：** 将 `ST_DONE` 中的 3 个行为级 `/` 替换为复用 **1 个 32 周期多周期移位减法除法器**，再将 `(X, Y, Z)` 乘除换成标准 `APM` 倒数查找/乘法，把 `ccl_3d_locator` Fmax 从 ~30MHz 推到 `150 MHz`！

### 方向 3：单目标 → “多目标并行 3D 跟踪 + 硬件卡尔曼/EMA 抗抖动滤波 + 智能边缘空洞填充”
- **效果炸裂点：** 普通选手的深度图黑洞多、框子在视频里一帧一跳像抽风；压榨后的效果应该是**如刀切般锐利、框子稳如泰山、遮挡空洞自然背景填充**！
- **具体优化指令：**
  1. **硬件 Joint-Bilateral / Cross-Guided 视差空洞补全（`hole_fill_guided.v`）：** 接在 `subpixel_lrc_med` 之后，当像素为 `16'hFFFF` 时，取左右两侧最近有效视差 `d_left, d_right` 与左校正图亮度差 `|I - I_left|, |I - I_right|`，**永远选择亮度更相似一侧的较小视差（背景优先）** 填入，彻底避免前景物体产生“拖尾光晕（Halo）”同时消灭 90% 的遮挡黑条！
  2. **多目标 CCL（4 个并行 3D 目标 + 8 帧 IIR 指数平滑）：** 将 `ccl_3d_locator` 从输出 TOP-1 升级为输出 **TOP-4 物体** 2D 框与 3D 质心，并做 $0.75 \cdot X_{prev} + 0.25 \cdot X_{curr}$ 硬件移位平滑（帧间框体抖动降低 4 倍）。

### 方向 4：双目 0 行同步锁相硬同步（彻底压平 `sync_err`）
- **改造目标：** 基于现有 `01_code/vsrc/dvp_rx.v` 与 `stereo_front.v`
- **具体优化指令：**
  1. **同源并行 SCCB 初始化 + 同步软复位脉冲：** 启动时用双路独立 I2C 控制器在**同一时钟节拍**同时广播写入 OV5640 软复位与帧控制寄存器（`0x3008`），确保两颗 sensor 内部时钟分频器同相起步；
  2. **行计数错位实时丢帧追赶（Auto-Align）：** 在前端帧同步控制器中监测 `|cnt_v_cam1 - cnt_v_cam2|`，若上电瞬态偏差 $> 1$ 行，通过短暂调节落后路 OV5640 `0x380E/0x380F`（VTS 总行数微调 ±4 行）在 2 帧内自动拉齐到 **严格 `0` 行偏差** 并锁定报警指示！

### 方向 5：硬件 256 级 Turbo 伪彩 LUT + 赛博朋克级 HDMI 四分屏 OSD HUD（零 CPU 开销本地炫技）
- **新增目标：** `fpga_sys/hdmi_hud_quad.v`
- **视觉设计（直接呈现在比赛评审 HDMI 监视器上）：**
  - **四分屏布局（720P / 1080P 输出）：**
    - 左上：左目校正图 + **硬件叠加目标 3D 锚框 `[X, Y, Z]` 十字准星**；
    - 右上：5 扇区雷达实景透视栏（每扇区顶部进度条实时绿/黄/红变色，直观展示哪个方向有障碍物！）；
    - 左下：硬件 **256 色 Turbo/Inferno 伪彩色深度图**（`16'hFFFF` 无效点统一置深炭黑，前景红色、中景黄绿、远景深蓝）；
    - 右下：**硬件点阵字库实时数据仪表盘 OSD**（FPS、行同步差 `SYNC_ERR=0`、有效像素率 `VALID=96.4%`、最近障碍距离 `MIN_Z=0.62m`、当前避障等级 `SAFE/WARN/DANGER`、SGM 模式标识 `128-DISP AD-CENSUS SGM`）。

---

## 三、 FPGA 系统总线、千兆网与声光避障优化（`fpga_sys/`）

1. **千兆网 RGMII 速率精确压榨与零丢包整形（Traffic Pacer）：**
   - `1280×720@30fps` 全流带宽计算：左图 `8bit` + 深度 `16bit` = `24 bit/px × 27.65 Mpx/s = 663.6 Mbps`。千兆以太网 UDP 极限净荷约 `940 Mbps`，带宽够用但必须避免 DDR3 突发读写瞬时飙到 1Gbps 冲垮 PC 网卡！
   - **优化方案：** 在 [udp_packet_framer.v](file:///D:/FPGA/fpga_sys/udp_packet_framer.v) 与 RGMII MAC 之间加 **硬件令牌桶包间间隔（IPG Pacer，每包 1400B 强制插入 350~500ns 最小帧隙）**，并开启千兆网口 **UDP 硬件 Jumbo / 行双拼包（1280×1B 单包行号 + 1280×2B 拆两包 1280B）**，确保 PC 端 `SO_RCVBUF=4MB` 接收 **零丢帧**！
2. **DDR3 QoS 四通道高效率突发调度：**
   - 统一升级 DDR3 AXI4 读写突发长度至 `32~64 beats`（1024B/2048B 行对齐突发），将行刷新冲突降到最低；采用 `Left_Raw` / `Right_Raw` / `Depth_Frame` 全独立 **Ping-Pong 三缓冲**，彻底锁死画面撕裂可能。
3. **声光倒车雷达级交互升级（[obstacle_5sector.v](file:///D:/FPGA/fpga_sys/obstacle_5sector.v)）：**
   - 把 `out_buzzer_en` 的单调高低电平升级为 **PWM 变频脉冲警报**：`SAFE` 静音绿灯；`WARN` 2Hz 慢速“滴—滴”黄灯；`DANGER` 根据 `max_disp_q4` 线性变频（`5Hz -> 12Hz -> 长鸣`）+ 红色爆闪，现场盲测演示极度抓人眼球！
   - 预留 `UART2 / RS485` 机械臂抓取接口：每帧末直接向下游机械臂发送 `<$PICK, X_mm, Y_mm, Z_mm, ANGLE_deg*CS>` ASCII 引导帧。

---

## 四、 PC 上位机与展示效果升维（`host_pc/`）

1. **渲染从 Matplotlib 升级到 `PyQtGraph / OpenGL` 极速真 30fps 引擎（保留现有纯 Python 算法核不变）：**
   - 当前 [workstation_3d.py](file:///D:/FPGA/host_pc/workstation_3d.py) 已验证 RANSAC（`94.5%+` 桌面内点）、PCA 旋转包围盒（长/宽/高误差 **`0.31%~0.88%`**）与抛物面体积积分（误差 **`0.23%`**）。
   - 后续只需在有网阶段将 3D Viewport 替换为 OpenGL `GLViewWidget`（支持 `300,000` 点实时 30fps 丝滑拖转），并增加：
     - **科幻风 3D 地面测量网格（Laser Grid）+ 半透明拟合桌面参考平面**；
     - **一键切换“智慧物流分拣模式（显示 L/W/H、体积 cm³、机械臂抓取中心十字）”与“具身避障导航模式（前方 5 扇区扇形激光雷达俯视图）”**；
     - **实测准确率仪表盘**：现场摆放已知尺寸标定块时自动对比显示 `< 1%` 实时误差条。

---

## 五、 交给 Neon 模型执行优化时的“防翻车”Prompt 铁律

每次指挥 Neon 优化任一模块时，**必须附上以下 4 条验收约束**：
1. **黄金模型先改先跑：** 修改算法行为（如位宽压缩、Guided 填洞、多目标跟踪）前，必须先同步更新 `/sim_python/` 并导出新 `.hex` 向量，验证合成精度退化 `< 0.15 px`；
2. **纯 Verilog-2001 + `iverilog` 先过 0 误差：** 修改后的 RTL 必须通过 [lint_verilog.py](file:///D:/FPGA/sim_python/lint_verilog.py) 与对应 `tb_*.v`（`D:\Tool\oss-cad-suite\bin\iverilog.exe -g2001`）跑通才能进 PDS；
3. **PDS 时序与告警零容忍：** 综合后强制检查 `Sdm-2010 == 0`、`WNS >= 0`（在目标 `100/125/150 MHz` 下无严重建立时间违例）；
4. **严格目录与契约隔离：** 严禁破坏 [PROJECT_PLAN.md](file:///D:/FPGA/docs/PROJECT_PLAN.md) §3 契约 1–3，严禁改动 `01_code` 已验证通过的 UART Bring-up 基线工程（新 720P 工程建议由 `/fpga_sys/` + `/fpga_core/` 集成建独立 PDS 工程）。
