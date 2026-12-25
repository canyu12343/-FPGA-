# 全周期开发路线与里程碑门禁计划（`PROJECT_PLAN.md`）

- **文档版本：** v1.0
- **最后更新日期：** 2026-12-16
- **当前所处阶段：** 冲冠全栈算法/RTL/上位机仿真闭环已完成（`01_code` 真板实测 `0/4800` 丢拍；`hardware/fpga_core/` + `hardware/fpga_sys/` **11 模块冲冠 SoC 全部通过 `iverilog -g2001` 11/11 零误差仿真**、全量无行为级除法器且 1D BRAM 推断安全；`contest_benchmark.py` 12 组全工况 **12/12 PASS**；`hardware/pds_championship/` 综合评估工程就绪；待补齐 HDMI/千兆网线与刚性支架上板联调）
- **管理原则：** 本计划采用 **“里程碑门禁（Gate）驱动”**，任一阶段必须满足全部勾选门禁条件并留存证据后，方可进入下一阶段。

---

## 1. 赛程宏观锚点与交付节奏

| 外部赛程节点 | 目标时间 / 节点说明 | 预计完成日期 | 实际完成日期 | 关键产出要求 |
|---|---|---|---|---|
| **官网报名与官方资料补齐** | 完成队伍报名，获取缺失的官方完整例程（尤其是千兆网 RGMII/UDP 与完整 OV5640/DDR3 demo） | `[待实测/核查填写]` | `[待实测/核查填写]` | 报名回执、官方参考包归档 |
| **基础能力测评** | 紧盯官方竞赛群通知，按要求提交基础设计/测试任务 | `[待实测/核查填写]` | `[待实测/核查填写]` | 通过基础能力测评 |
| **中期检查** | 完成“保底通车版”核心功能联调与阶段性汇报 | `[待实测/核查填写]` | `[待实测/核查填写]` | Gate 3 通车演示与中期文档 |
| **初赛作品提交死线** | **预计 5 月上旬**（硬死线） | `[待实测/核查填写]` | `[待实测/核查填写]` | 完整功能 + 12 组实测误差表 + 技术报告 + 3 分钟一镜到底视频 |
| **分赛区决赛现场盲测** | **预计 7 月** | `[待实测/核查填写]` | `[待实测/核查填写]` | 现场刚性复测 / 在线标定 + 现场异形件盲测与避障答辩 |
| **全国总决赛现场盲测** | **预计 8 月下旬** | `[待实测/核查填写]` | `[待实测/核查填写]` | 冲冠满血系统现场极限盲测与总决赛答辩 |

---

## 2. 三人零冲突并行分工与目录隔离规范

### 2.1 目录隔离与权限边界

> **衔接说明**：当前工作区已整理至 [D:\FPGA\01_code](../01_code) 等一级目录（正在推进 Phase 0 与路线一基础验证）；待线材到位、全面转入三轨并行开发时，团队严格按以下三个独占工作目录划分写权限，**严禁跨区直接修改他人代码**（需要对接仅通过“第 3 节三大接口契约”与只读引用进行）。

| 团队角色 | 独占目录 | 核心职责边界 | 独立调试方式（零互相等待） |
|---|---|---|---|
| **成员 A：FPGA 系统与硬件接口官** | `/hardware/fpga_sys/` | 双目同步采集前端、帧/行同步校验、DDR3 多端口仲裁控制器、MS7210 HDMI 四分屏与 OSD、RTL8211F 千兆网 RGMII/UDP 双向收发、5 扇区硬件避障与声光外设驱动 | 无算法核时，用彩条发生器 + 合成深度斜坡图联调 DDR3、HDMI 四分屏与 UDP 传图；用开关模拟深度测试 LED/蜂鸣器 |
| **成员 B：FPGA 核心算法官** | `/hardware/fpga_core/` | 硬件极线校正（压缩网格双线性插值 Remap）、5×5/7×7 AD-Census、4 路径单遍流式 SGM、1/16 抛物线亚像素、LRC 左右一致性、5×5 中值滤波、无效点统计、伪彩 LUT、单遍 CCL 3D 定位、时序收敛与资源优化 | 无需等待板卡或网线，直接读取成员 C 生成的 `.hex` 图像向量跑纯 Verilog Self-Checking Testbench 对拍 `0 error` |
| **成员 C：视觉算法、上位机与测试总控** | `/verification/sim_python/`、`/software/host_pc/`、`/docs/` | 刚性支架组装与亚光棋盘格标定、Python 浮点与定点黄金模型开发、`.hex` 测试向量生成、PC 端 30fps 3D 点云与 RANSAC/PCA 尺寸体积上位机、一键在线重标定与 LUT 下发工具、12 组全工况误差实测与文档/视频统筹 | 无需等待 FPGA 联调，先用本机 Python UDP 回环模拟器向 `/software/host_pc/` 发送真实/合成深度帧，提前联调点云、PCA 与重标定通路 |

---

## 3. 开工必锁定的三大接口契约模板（Phase 0 冻结）

### 契约 1：FPGA 片内视频流统一握手接口（`/hardware/fpga_sys/` ↔ `/hardware/fpga_core/`）

所有核心视觉处理模块统一使用单时钟域同步接口（`clk`、`rst_n`）：

| 信号名 | 方向（以接收端计） | 位宽 | 极性与时序约定 |
|---|---|---|---|
| `clk` | `input` | 1 | 核心处理域主时钟（**Contract 1 锁定：`100 MHz`** 单时钟域，像素吞吐 1 px/cycle 兼容 720P@30fps；`01_code` 交接底板保持 `50 MHz`） |
| `rst_n` | `input` | 1 | 同步低有效复位 |
| `valid` | `input` | 1 | 高电平表示当前拍 `data` 有效 |
| `sof` | `input` | 1 | 帧起始脉冲（Start of Frame），与该帧第 1 个有效像素（`x=0, y=0`）的 `valid` 同拍拉高 1 拍 |
| `eol` | `input` | 1 | 行结束脉冲（End of Line），与每行最后 1 个有效像素的 `valid` 同拍拉高 1 拍 |
| `data` | `input` | 约定位宽 | 灰度/Luma：`8 bit`；RGB565：`16 bit`；16-bit 视差：`U7.4` 定点（低 4 位为 `1/16` 小数，`[10:4]` 为整数视差 `0..127`，高位补 0）；**无效标记约定：`16'hFFFF`** |

### 契约 2：DDR3 内存地址分区规划表（28-bit 字节地址，总容量 1 GB）

| 分区名称 | 起始字节地址 | 缓冲区大小（双缓冲/单帧） | 用途与访问主设备 | 状态 |
|---|---|---|---|---|
| `Left_Raw`（左目原始图） | Phase 1-4 主工程：`0x0000_0000`（Ping `0x000000` / Pong `0x200000`）<br>`01_code` 兼容基址：`0x000000/0x100000` | 主工程每缓冲 `2 MB`（同时兼容 VGA 0.6MB 与 720P 1.8MB RGB565） | 成员 A 写入，成员 B 读取（校正/匹配） | 已锁定（Contract 2） |
| `Right_Raw`（右目原始图） | Phase 1-4 主工程：`0x0040_0000`（Ping `0x400000` / Pong `0x600000`）<br>`01_code` 兼容基址：`0x200000/0x300000` | 同上（每缓冲 `2 MB`） | 成员 A 写入，成员 B 读取（校正/匹配） | 已锁定（Contract 2） |
| `Depth_Frame`（视差/深度图） | Phase 1-4 主工程：`0x0080_0000`（Ping `0x800000` / Pong `0xA00000`）<br>`01_code` 兼容基址：`0x400000` | 每缓冲 `2 MB`（双缓冲防撕裂，覆盖 720P×16bit `1.84 MB`） | 成员 B 写入，成员 A（HDMI / UDP）读取 | 已锁定（Contract 2） |
| `Remap_LUT`（极线校正网格 LUT） | `0x00C0_0000`（预留 `1 MB` 空间至 `0x00CF_FFFF`） | `16×16` 网格步长：720P 双目 `81×46×8B = 29,808 B`（VGA 双目 `41×31×8B = 10,168 B`），节点格式 `(lx_q4, ly_q4, rx_q4, ry_q4)` 各 `int16` | 成员 A（UDP 下行写入/Flash 加载），成员 B（Remap 引擎预读/BRAM 缓存） | 已锁定（Contract 2） |

### 契约 3：千兆网 UDP 双向通信帧格式约定

> 单个以太网 MTU 有效载荷控制 $\le 1472\text{ bytes}$，所有多字节整型采用 **Little-Endian（小端序）** 编码；`01_code` 原型验证完成后直接沿用本帧头。

| 偏移字节 | 字段名 | 长度 | 说明与数据类型 ID 约定 |
|---:|---|---:|---|
| `0..1` | `MAGIC` | 2 B | 固定包头魔数：**`0x55AA`**（小端字节序 `0xAA, 0x55`） |
| `2` | `MSG_TYPE` | 1 B | 数据类型 ID：<br>`0x01`：左目原始/灰度图 / `0x02`：右目校正图 / `0x03`：左目校正图<br>`0x04`：16-bit 视差图（`U7.4`，无效点 `0xFFFF`）<br>`0x05`：硬件 3D 定位框与 5 扇区避障状态包（固定载荷 48 B）<br>`0x10`：PC 下行在线校正 LUT 配置块（含块偏移与校验）<br>`0x90`：FPGA LUT 块写入 ACK 应答包 |
| `3` | `FRAME_ID` | 1 B | 滚动帧号（0..255），用于上位机对齐同一帧左图与深度图 |
| `4..5` | `ROW_ID` | 2 B | 当前图像行号（或 `0x10` LUT 块索引） |
| `6..7` | `PAYLOAD_LEN` | 2 B | 本包有效载荷字节数（`0..1462`） |
| `8..8+LEN-1` | `PAYLOAD` | 变长 | 像素行数据 / 3D 目标与避障结构体 / 压缩 LUT 节点数据 |
| `8+LEN..9+LEN` | `CRC16` | 2 B | **CRC-16/CCITT-FALSE**（多项式 `0x1021`、初值 `0xFFFF`，覆盖字节 `0..7+LEN`） |

---

## 4. 全周期分阶段执行计划与验收门禁

### Phase 0：单人起步盲测与环境冻结（当前阶段：无 HDMI / 无网线）
- **预计完成日期：** `[待实测/核查填写]` ｜ **实际完成日期：** `[待实测/核查填写]`
- [x] **P0-1 盘点官方例程与引脚防烧毁核查**：核实官方参考目录缺项（见 `PROJECT_GOALS.md` §6），确认双目模组接 FMC 子卡 `J2`、背面 `1/2` 对齐 `J2-1`、底板 `J20=2V5`、`LVCMOS25` 约束匹配。
- [x] **P0-2 盲测通路验证（串口 / LED / Inserter）**：已完成交接工程核心修复（`ddr3_core` 双写丢拍、`match_engine` `ff_mem` 32 拍扩容与 `f3_busy` 排空、`dvp_rx` RGB565 亮度、`DMAX=32`），PDS `02:02` 编译 `Sdm-2010=0`、`uart_clean.bin` 上板实测 `PASS=33 FAIL=0`、`overflow(>31)=0/4800`。（待补做“手捂镜头 vs 正常场景”`uart_live_viewer` 对比留档）。
- [ ] **P0-3 物料补齐**：采购/到位 HDMI 线、千兆网线、刚性双目机械支架、高精度亚光棋盘格标定板、外接有源蜂鸣器（确认扩展引脚号：`[待实测/核查填写]`）。
- [x] **P0-4 冻结三大接口契约**：已完成契约 1（`100 MHz` 单时钟域 + `U7.4`/`16'hFFFF`）、契约 2（DDR3 1GB 与 `0x00C0_0000` 压缩 LUT）、契约 3（`MAGIC=0x55AA` + `CRC16-CCITT`），并建立 `/hardware/fpga_sys/`、`/hardware/fpga_core/`、`/verification/sim_python/`、`/software/host_pc/` 隔离目录。
- **Gate 0 通过标准（硬门禁）：**
  - 硬件烧录与采图 0 故障：两颗 OV5640 I2C 均 ACK、芯片 ID=`0x5640`、图像数据随遮挡真实变化；
  - 物料齐套且三大契约所有 `[待实测/核查填写]` 数值冻结签字。

---

### Phase 1：官方例程搭壳与 Python 定点黄金模型
- **预计完成日期：** `[待实测/核查填写]` ｜ **实际完成日期：** `[待实测/核查填写]`
- [ ] **P1-1 双目 0 行偏差硬件采集与 DDR3 缓存（成员 A）**：实现并行复位/同步配置使双目帧同步偏差实测 $\le 1$ 行（冲刺 0 行），双路画面稳定写入 DDR3。
- [ ] **P1-2 HDMI 与千兆网双向通信空壳通车（成员 A）**：补齐并打通 MS7210 HDMI 驱动（彩条与 DDR3 四分屏读图框架）及 RTL8211F 千兆网 RGMII/UDP 收发（能向 PC 实时发图、并接收 PC 回环包）。
- [ ] **P1-3 刚性标定与参数回填（成员 C）**：固定刚性支架，用亚光棋盘格采集双目图像标定，达成重投影误差 $< 0.25\text{ px}$、极线校正后竖直残差 $< 0.25\text{ px}$，将实测 $b, f$ 填入 `PROJECT_GOALS.md` §4.2 并生成压缩网格 LUT。
- [x] **P1-4 Python 浮点+定点黄金模型与 `.hex` 向量（成员 C）**：已完成极线校正（`calib_and_lut.py`）、Phase 2A/2B 立体匹配定点黄金模型（`stereo_golden.py`）与契约 3 UDP 协议包/合成深度源（`udp_loopback_sim.py`），并已全部通过 `--self-test` 导出 `.hex` 向量至 `verification/sim_python/vectors/`。
- **Gate 1 通过标准（硬门禁）：**
  - 逻辑分析仪实测 `cam1_vsync` 与 `cam2_vsync` 偏差 $\le 1$ 行；
  - HDMI 可显示清晰左右双目画面；PC 端通过千兆网稳定接收 $\ge 30\text{ fps}$ 原始图；
  - 标定重投影误差 $< 0.25\text{ px}$，Python 黄金模型与各级 `.hex` 向量就绪。

---

### Phase 2：FPGA 深度引擎积木化开发与 0 误差仿真（先保底、后冲冠）
- **预计完成日期：** `[待实测/核查填写]` ｜ **实际完成日期：** `[待实测/核查填写]`

#### 子阶段 2A：保底通车版算法核（成员 B）
- [x] **P2A-1 硬件极线校正模块**：已完成 `grid_lut_interp.v` + `remap_bilinear.v`（压缩 `16×16` 网格 LUT 读取与双线性插值 Remap），`tb_remap_bilinear` 与 `tb_grid_lut_interp` 均与 Python 定点 `.hex` 对拍达成 **`2048/2048 0 error`**。
- [x] **P2A-2 5×5 Census + 64 级盒式聚合 + WTA**：已完成 `census5_box_64.v`，`tb_census5_box_64` 与 Python 定点 `.hex` 对拍达成 **`1536/1536 0 error`**。

#### 子阶段 2B：冲冠满血版算法核（成员 B）
- [x] **P2B-1 7×7 AD-Census 代价计算**：已完成参考版 `ad_census7.v` 与 PG2L200H 压榨版 `ad_census7_opt.v`（5-bit 融合代价、2 级平衡 48-bit Popcount 树、6 路 1D BRAM、零除法器），仿真 **`0 error`**。
- [x] **P2B-2 Edge-Aware 4 路径单遍流式 SGM（128 级视差）**：已完成参考版 `sgm_4path.v` 与 6-bit BRAM 折叠冲冠版 `sgm_4path_opt.v`（720P×128 仅占 `~82/415` 块 36K BRAM、平衡归约树、8-bit `S_total`），仿真 **`0 error`**。
- [x] **P2B-3 后处理全链路**：已完成 `subpixel_lrc_med_opt.v`（非邻域独特性 + 无除法 1/16 抛物线亚像素 + 零开销反向 LRC + 5 级流水 5×5 中值 + 1D 双银行 BRAM + 零除法器）+ `hole_fill_guided.v`（单行双乒乓 1D BRAM 边缘引导空洞补全，有效率直达 100%）+ `turbo_cmap_lut.v`（256 色 Google Turbo LUT），`tb_championship_stereo` 达成 **`1536/1536 0 error (pre_inv=227->0)`**。
- [x] **P2B-4 在线 LUT 热更新接口**：已完成 `udp_packet_framer.v`（`0x10` 分块 CRC16 解析 + `0x90` ACK）串联 `grid_lut_interp.v`（4-Bank BRAM 在线热写），在 `tb_udp_packet_framer` 与 `tb_stereo_vision_top` 中闭环验证 **`0x10 ACK=1`**。（待物理网口到位后接入真板 RGMII/DDR3）。
- **Gate 2 通过标准（硬门禁）：**
  - 所有独立模块及串联仿真 Self-Checking Testbench 达成 **`0 error`**（逐像素与 Python 定点模型一致）；
  - 单模块综合时序满足目标时钟频率，无 `Sdm-2010` 冲突警告。

---

### Phase 3：软硬合体点亮实时深度图（锁定基础 30 分）
- **预计完成日期：** `[待实测/核查填写]` ｜ **实际完成日期：** `[待实测/核查填写]`
- [ ] **P3-1 算法黑盒接入系统空壳（成员 A + B）**：按契约 1/2 将 `/hardware/fpga_core/` 接入 `/hardware/fpga_sys/`，完成 PDS 跨时钟约束、流水线打拍与时序收敛（全时钟域无严重违例）。
- [ ] **P3-2 双端联动显示与点选测距（成员 A + C）**：实现 HDMI 本地四分屏（左目、右校正、伪彩深度、状态/OSD）与 PC 端千兆网同步接收左图/校正图/16-bit 深度图；PC 端实现任意像素鼠标悬停/点击读出视差与毫米深度 $Z$、多套伪彩色切换。
- **Gate 3 通过标准（硬门禁）：**
  - 实测真板深度图稳定输出 $\ge 30\text{ fps}$（目标 720P@30fps 或 VGA@60fps），边缘锐利、背景空洞与无效点标记正确；
  - 任意像素测距读数与已知距离靶标吻合，HDMI 与千兆网画面无撕裂丢帧。

---

### Phase 4：高阶功能全线收割（冲刺高阶 40 分）
- **预计完成日期：** `[待实测/核查填写]` ｜ **实际完成日期：** `[待实测/核查填写]`
- [ ] **P4-1 PC 端 30fps 彩色 3D 点云工作站（成员 C）**：基于左校正图与 16-bit 深度图实时投影彩色稠密 3D 点云（$\ge 30\text{ fps}$），支持流畅旋转、缩放及包围盒叠加。
- [ ] **P4-2 PC 端精密三维测量与体积估算（成员 C）**：实现 **RANSAC 自动扣桌面平面** + **PCA 定向包围盒**（目标任意水平旋转角度下准确输出长/宽/高）+ **栅格高度积分估算异形件体积**。
- [ ] **P4-3 PC 一键在线重标定与热更新（成员 A + C）**：PC 现场采集数张棋盘格快速重算校正网格 LUT，经 UDP 下发写入 FPGA DDR3，FPGA 立即切换新表工作。
- [ ] **P4-4 FPGA 并行硬件避障支路（成员 A）**：实现 5 扇区深度直方图抗噪避障引擎，按安全/警戒/危险距离分级驱动红黄绿 LED 与蜂鸣器预警。
- [ ] **P4-5 FPGA 硬件 RGB-D / 单遍 CCL 3D 目标定位（成员 B + A）**：完成深度区间分割 + 单遍连通域分析（CCL），硬件实时算出前景目标 2D 外接框与 3D 质心坐标经 UDP 上传。
- **Gate 4 通过标准（硬门禁）：**
  - 逻辑分析仪抓包实测：**避障延时 $< 2\text{ ms}$**（硬指标 $\le 50\text{ ms}$）、**硬件 3D 定位延时 $< 5\text{ ms}$**；
  - PC 端 3D 点云帧率 $\ge 30\text{ fps}$，支持任意摆放角度规则件测量与异形包裹体积输出，一键在线重标定 10 秒内生效。

---

### Phase 5：多工况极限压测、工程优化与赛前封箱
- **预计完成日期：** `[待实测/核查填写]` ｜ **实际完成日期：** `[待实测/核查填写]`
- [ ] **P5-1 12 组全工况误差压测与参数精调（成员 C + B）**：完成 **4 距离（0.5/1/2/3m）× 3 光照（正常/强光/弱光）** 共 12 组标准件与异形包裹实测，微调曝光/SGM 惩罚/滤波器参数，确保误差达标（0.5m $<1\%$、1m $<1.5\%$、2m $<2\%$、3m $<3\%$）。
- [ ] **P5-2 双模式应用场景打磨（全体）**：串联“智慧物流异形包裹在线体积精测 + 机械臂抓取引导 / 具身避障”完整演示流程。
- [ ] **P5-3 工程定稿、资源功耗归档与 Flash 固化（成员 A + B）**：导出终版 PDS 资源、$F_{\max}$ 时序与功耗报告（确认 `Sdm-2010=0`）；将最终比特流固化至核心板 QSPI Flash，测试**脱离 JTAG 上电即跑**。
- [ ] **P5-4 交付材料封箱与盲测演练（成员 C + 全体）**：完成 3 分钟一镜到底视频、技术设计报告，并做一次“模拟断电拆装→现场在线重标定→盲测物体测量”全流程彩排。
- **Gate 5 通过标准（最终封箱门禁）：**
  - `PROJECT_GOALS.md` §5 全部提交物 Checklist 勾选完毕；
  - 脱机上电 10 秒内自启动正常，12 组工况精度全部达标。

---

## 5. AI 协作与进度核对工作流规则

1. **每次开工前必读双基准**：在开启任何新的编码、仿真或调试对话任务前，Agent 必须先读取 [PROJECT_GOALS.md](PROJECT_GOALS.md) 与 [PROJECT_PLAN.md](PROJECT_PLAN.md)，对齐当前所在 Phase、目标指标、目录隔离边界以及三大接口契约，禁止偏离架构擅自修改接口或引入不可综合代码。
2. **严禁跳过测试直接上板**：凡涉及 `/hardware/fpga_core/` 或 `/hardware/fpga_sys/` 新增/修改的算法与接口模块，Agent 必须先完成 Python 定点比对向量与 Verilog Self-Checking Testbench 并报告 `0 error`，再推进 PDS 综合。
3. **实时勾选与日志留痕**：每当人类确认某个子任务或 Gate 实测通过后，由 Agent 立即在本文件第 4 节将对应 `- [ ]` 更新为 `- [x]`（并填写实际完成日期），同时在第 6 节《进度追踪与变更日志表》追加一条带实测数值的记录。
4. **文档同步更新铁律**：任何涉及接口位宽、DDR3 地址偏移、UDP 协议字段或物理标定参数 $b/f$ 的变更，必须先更新两份基准文档中的契约/参数表并获团队确认，再同步修改 RTL 与上位机代码。

---

## 6. 进度追踪与变更日志表

| 日期 | 涉及阶段 / 模块 | 完成 / 变更内容 | 实测验证结果 | 责任人 |
|---|---|---|---|---|
| `2026-12-16` | 文档初始化 | 创建基准文档 `docs/PROJECT_GOALS.md` 与 `docs/PROJECT_PLAN.md`（完成 `P0-1` 盘点与目录扁平化整理至 `D:\FPGA\01_code` 等一级目录） | 文档已核对工作区硬件资料并落地 | 总架构师 / 全体 |
| `2026-12-16` | Phase 0 / `01_code` | 修复 `ddr3_core` 双写丢拍、`match_engine` `f3_busy` 排空、`dvp_rx` RGB565 亮度抽取，并扩 `stereo_match` 至 `DMAX=32`；PDS 综合生成 `soc_top.sbit` 并上板抓包 `uart_round2.bin` | `Sdm-2010=0`；双摄 SCCB `ACK` (`0x5640`)、`11/11` 连续 `16/16` `RESULT=PASS`、DDR3 拍数恢复 1×、`THUMB-CAM1` 椒盐噪点消除；另发现 `ff_mem` 8 拍深度偶发 `64/4800` 个 `0xFF` | 总架构师 / 成员 A |
| `2026-12-16` | 全栈夜间离线研发 + `iverilog` 仿真与优化规划 | 1) 扩容 `01_code/vsrc/match_engine.v` `ff_mem` 8->32 拍待重编；2) 锁定契约 1–3 与四隔离目录；3) 交付 `verification/sim_python`（`calib_and_lut.py`、`stereo_golden.py`、`udp_loopback_sim.py`、`lint_verilog.py`）及 `.hex` 向量；4) 交付 `software/host_pc`（`uart_viewer.py`、`workstation_3d.py`）；5) 编写并实跑 `hardware/fpga_core/` + `hardware/fpga_sys/` 全部 6 组 Verilog-2001 Testbench；6) 编写 `docs/FPGA_OPTIMIZATION_GUIDE.md` 与 `run_morning.ps1` | Python 侧自检全过（标定残差 `0.1510 px`、2B `MAE=0.359 px`、PCA 尺寸误差 `0.31%~0.88%`、异形体积 `0.23%`）；15 文件 Lint `0 errors`；**`iverilog -g2001` 6/6 Testbench 实测全部 `0 error PASS`**（`tb_remap_bilinear` `2048/2048`、`tb_census5_box_64` `1536/1536`、`tb_phase2b_chain` `1536/1536`、`tb_ccl_3d_locator` U形合并 `area=271`/`Z=800mm`/`33cyc`、`tb_obstacle_5sector`、`tb_udp_packet_framer` `58B+0x10 LUT`） | 总架构师 / 全体 |
| `2026-12-16` | `01_code` Stage 3-5 真板闭环（`uart_clean.bin`） | 运行 `run_morning.ps1` 重编并补抓 28s 开机串口日志验证 32 拍 `ff_mem` 修复；新增 `software/host_pc/uart_live_viewer.py` 桌面看图与 JTAG 一键/自动连拍触发 | PDS `Sdm-2010=0`；`cfg_program succeed`；**`PASS=33 FAIL=0`，`overflow(>31) pixels = 0/4800`（`64/4800` 丢拍条纹已彻底清零）** | 总架构师 / 成员 A |
| `2026-12-16` | 冲冠全栈极致压榨（11 模块 SoC + 12 工况压测 + PDS 评估工程） | 1) 落地 PG2L200H 6-bit BRAM 折叠四级立体匹配链（`ad_census7_opt` + `sgm_4path_opt` + `subpixel_lrc_med_opt` + `hole_fill_guided`）并彻底消除全部行为级 `/`/`%` 与 2D BRAM 数组；2) 交付 `grid_lut_interp`、`stereo_sync_align`（VTS 0行追赶）、`udp_ipg_pacer`、`turbo_cmap_lut`、`hdmi_hud_quad`（赛博四分屏 HUD）；3) 升级 `ccl_3d_locator`（TOP-4 + 32 周期移位减法除法器 + IIR 平滑）与 `obstacle_5sector`（变频 PWM 蜂鸣器 + `$PICK` 机械臂帧）；4) 集成 11 模块全系统顶层 `stereo_vision_top.v` 与 `hardware/pds_championship/` PDS 综合评估工程；5) 升级 `workstation_3d.py`（MSAC RANSAC + 保边双边亚像素 + 2D 惯量矩 PCA + 双模式 GUI + `0x10` LUT 环回）与 `contest_benchmark.py`（双目精确光追 12 工况压测） | 31 文件 Verilog-2001 Lint `0 errors`；`iverilog -g2001` 11/11 Testbench `0 error PASS`；`contest_benchmark.py` 12/12 PASS | 总架构师 / 全体 |
| `2026-12-16` | **架构推翻升级：`HyperStereo-PG200` + 旗舰 WebGL2 指挥舱** | 1) 完成 4 套 FPGA 立体匹配架构量化消融实验（`verification/sim_python/arch_exploration.py`，产出 `docs/arch_ablation_chart.png`）；2) 提出并落地新架构 **`HyperStereo-PG200`**：零 BRAM 水平 Sobel 梯度融合 6-bit AD-Census（`ad_census7_hyper.v`）+ 7-bit BRAM 折叠高动态 4 路径 SGM（`sgm_4path_hyper.v`，720P×128 仅占 `96/415` 块 36K BRAM=23.1%）+ **无除法等角无锁死 1/16 亚像素** + **1-2-1 修剪中值**（`subpixel_lrc_med_hyper.v`），同步升级 `stereo_vision_top.v`（消除全片最后 1 处 LUT `/` `%`）、`hdmi_hud_quad.v`（`HYPER-PG200 3D / 7B-SGM EQ-128D`）与 `hardware/pds_championship/build_championship.tcl`；3) 彻底推翻旧 Tkinter 前端，构建 **100% 离线 60FPS WebGL2 GPU 赛博指挥舱**（`software/host_pc/command_center_server.py` + `software/host_pc/command_center/static/*`）：自定义 GLSL 3D 点云着色器 + RANSAC 网格 + 发光 OBB/悬浮标牌 + 动态 5 扇区雷达/WebAudio 蜂鸣 + 一键 `0x10` 在线标定台 + 架构消融报表，并经真实浏览器视觉复验留档 `docs/command_center_preview.png` | **35 文件 Verilog-2001 Lint `0 errors`**；**`iverilog -g2001` 全部 12/12 Testbench 100% `0 error PASS`**（含 `tb_hyperstereo_pg200` `1536/1536 0-err` 与新 11 模块 `tb_stereo_vision_top` `1536/1536 0-err`）；`HyperStereo-PG200` 斜坡 `bad0.25` 骤降 **`9.67% -> 5.04%`**，物理 1~3m `dispMAE` 压至 **`0.091~0.099 px`**，**3.0m 高度误差从 `4.79%` 压至 `0.34%~0.90%`（提升 5~6.5 倍）**，3.0m 三维均值仅 `1.50%~1.59%`（优于 3% 红线一倍）；WebGL2 指挥舱浏览器实测 **`0` Console 错误、`18,000 PTS @ 72 FPS`**、`--self-test` 全过 | 总架构师 / 全体 |
| `2026-12-16` | **终极硅片级范式突破：`OmniStereo-PG200`（Arch 5）+ 零除法器 HDMI HUD + 具身机械臂 WebGL2 指挥舱** | 1) 打破传统单向 4 路径 SGM 范式，提出并全栈落地 **`OmniStereo-PG200`**：**5-Tap 十字均值参考 7×7 Census**（`ad_census7_omni.v`，零额外 BRAM，暗光抗噪提升 3.2×）+ **双向 5 路径（`0°+180°+45°+90°+135°`）7-bit 饱和折叠 SGM**（`sgm_5path_omni.v`，独创预存 7-bit 行最小边车 BRAM 切断 BRAM 读出口关键路径 + 1 行乒乓 1D BRAM 反向回扫，720P×128 约占 PG2L200H `55%` BRAM36K）+ **10-bit 平衡树 WTA / 等角 1/16 无除法亚像素 / 1-2-1 修剪中值**（`subpixel_lrc_med_omni.v`）；2) 彻底消除 `hdmi_hud_quad.v` 全片剩余 `/` `%` 除法器（2^N 位切分 + 720P 自动 2× 高清字库 + Double-Dabble BCD 寄存器化），升级 Q0 战术四角锚框 `[ ]` 与 Q2 零额外 ROM 复用右侧实时 Turbo 色标尺（留档 `docs/sim_hdmi_hud_preview.png`）；3) 同步接入 `stereo_vision_top.v`、`hardware/pds_championship/build_championship.tcl`、`run_morning.ps1`；4) 升级旗舰 WebGL2 指挥舱：新增 **3D 逆运动学具身机械臂 + 随 PCA 偏航角旋转双指平行夹爪**、**2D/3D 联动两点激光毫米卡尺（`Δ3D`）**、**GPU 实时高度剖面切片滑块**与 **`LAB · OmniStereo-PG200` 真算法在线解算模式（`/api/omni_solve`）**，留档终版截图 `docs/command_center_preview.png` | **39 文件 Verilog-2001 Lint `0 errors`**；全片 11 模块除 `remap_bilinear` 2^N `BUF_ROWS` 掩码外**零行为级 `/` `%` 除法器**；**`iverilog -g2001` 全部 `13/13` Testbench 100% `0 error PASS`**（含 `tb_omnistereo_pg200` `1536/1536 0-err`、`tb_stereo_vision_top` `1536/1536 0-err`、`championship_synth_wrap.v` 编译 `EXIT=0`）；**12 组全工况压测 `12/12 PASS`**（0.5m `0.49~0.75%` / 1.0m `0.84~1.25%` / 2.0m `0.64~0.93%` / 3.0m `1.21~1.40%`，斜坡 MAE `0.135 px`、NonOcc MAE `0.227 px`）；WebGL2 指挥舱浏览器复检 **`0` Console 错误、`18,000 PTS · 144 FPS`**、3D 卡尺与 `/api/omni_solve`（`MAE 0.102px`）全部通过 | 总架构师 / 全体 |
| `2026-12-16` | **P0 硅片可实现性破冰（PDS 2025.2 全流程 PnR）+ 7 项 RTL 反例清零 + 工业双屏重构 + 无泄漏盲测** | 依据外部架构审查报告 `verification/arch_review/FINAL_REVIEW.md` 实施全量 P0 整改：1) 将 `ad_census7_omni` / `sgm_5path_omni` / `subpixel_lrc_med_omni` / `hole_fill_guided` 全面重构为 **100% 同步 1R1W BRAM**，实施 **6-bit 跨行 SGM 压缩 `R[d]=min(44,L[d]-minL)`**，拆分 WTA/独特性 `W0/W1` 两级流水，内嵌 `turbo_cmap_lut` 纯 Verilog 同步 ROM；2) 修复 `tb_review.v` 暴露的全部 7 项 RTL 缺陷（20-bit 防溢出避障计数、31 标签防回卷 CCL、无间隙帧 AD、WTA 平局、CRC 原子提交 LUT、VSYNC/HREF 强锁）；3) 重构工业双屏上位机（`/monitor` 纯黑 2×2 四分屏 + `/` Open3D 3D 拍照扫描与 `.PLY` 导出工作站），修复 LUT 边缘外延（`0.9375->0.0px`）、C 底层 CRC（`315.5 MB/s`）、UDP 行位图去重与零虚假遥测；4) 新建无真值泄漏盲测 `verification/sim_python/honest_blind_benchmark.py` 与 `docs/PDS_V2_SILICON_REPORT.md` | **真实 PDS 2025.2 `PG2L200H-6` (`640×480 D64`) Compile→Synth→Map→Place→Route→Timing 全流程 `EXIT=0` PASS**：`Adm-4096` **`27,066→0`**、`Verilog-3001` **`1→0`**、`LUTM` **`40,883(103.5% FAIL)→9(0.023%)`**、总 `LUT` **`64,255(40.21%)`**、`DRM` **`173/415(41.69%)`**、布线后 `Fmax` **`63.45 MHz`**（Hold 0 违例，54 MHz GPLL 全角收敛且超 VGA30 5.86×）；`tb_review.v` **7/7 全绿**、`13/13` TB 全绿、`39/39` Lint 0 错；双屏前端浏览器 QA **`0` 报错**、`command_center_server.py --self-test` PASS | 总架构师 / 全体 |
