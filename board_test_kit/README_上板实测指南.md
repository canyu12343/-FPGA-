# 盘古 200（PG2L200H）双目 OV5640 独立上板实测指南

本文件夹（`D:\FPGA\board_test_kit\`）为你整理了**无需依赖 AI 额度、可直接独立在开发板上执行的全部实测脚本**。  
所有实测产物都会自动保存在 **`D:\FPGA\board_test_kit\results\`** 目录中；等额度恢复后，直接让我验收 `results/` 目录即可！

---

## 0. 上电前接线核查（防烧毁）

1. **双目 OV5640 模组**：确认已稳固插接在盘古 200 双目扩展口（电源 3.3V / GND / 1 脚方向与丝印一致，禁止带电插拔）。
2. **JTAG 下载器**：连接开发板 JTAG 接口与电脑 USB。
3. **板载 Type-C USB-UART**：连接开发板 UART 口与电脑，设备管理器确认串口号（默认 **`COM9`**；若不是 COM9，在命令中把 `-Port COM9` 改为实际端口）。
4. **供电**：接通开发板电源，打开电源开关。

---

## 任务 1：编译并烧录最新 v5/v6.1 实时双目串口固件（约 3 分钟）

本固件使用 `dual_ov5640_uart_top.v` + `ov5640_dual_init_sync.v`（已开启**硬件 180° 正像翻转**、**双目主从曝光联锁 AE Lock**、**I2C NACK/超时容错**、**921600 8N2 CRC16 保护**）。

1. 先打开紫光 PDS 2025.2 的 **Programmer / Configuration** 工具并保持后台服务开启（默认监听 `127.0.0.1:65510`）。
2. 在 PowerShell 运行：
```powershell
cd D:\FPGA\board_test_kit\01_build_and_program
powershell -ExecutionPolicy Bypass -File .\run_build_and_prog.ps1
```
- 首次运行会自动用 PDS 编译生成 `.sbit`（约 2–3 分钟）并立即烧录到 PG2L200H；后续再次烧录可省略编译（需要重新编译时加 `-Rebuild`）。
- 烧录完成后，观察板载 LED：初始化完成且双目锁定时状态灯应正常点亮/心跳。

---

## 任务 2：COM9 实时双目基础验收（约 1 分钟）

确保双目镜头对着有丰富纹理的桌面/物体（不要捂住镜头），**确保串口助手/其他程序没有占用 COM9**，运行：

```powershell
cd D:\FPGA\board_test_kit\02_com9_acceptance
python -s -B -u .\com9_board_accept.py --port COM9 --frames 20 --out-dir D:\FPGA\board_test_kit\results\02_com9_acceptance
```

它会自动完成并保存以下所有验收证据：
- 连续抓取 20 帧双目图像，校验 **CRC-16/CCITT 零错误**；
- 校验 **`flip_hw=1`（硬件正像）**、**`ae_locked=1`（主从曝光联锁）**、**`cam1_ok=1 & cam2_ok=1`**；
- 计算 **8 帧静止时域噪声（std）**、**左右目平均亮度差（|meanL - meanR|）**、**双目帧同步偏差（skew_ms & cam1/cam2 帧号差）**；
- 导出 `sample_pair_sidebyside.png`（请肉眼核对画面是否为**正向直立、非倒置**）和 `com9_acceptance_report.json`。

### 可选加分项：单目断连容错实测（拔掉右目测 `ae_locked=0`）
如方便在**断电后**测试：断电拔下 CAM2（右目）→ 上电重新烧录 → 运行：
```powershell
python -s -B -u .\com9_board_accept.py --port COM9 --frames 5 --tag right_eye_unplugged --out-dir D:\FPGA\board_test_kit\results\02_com9_acceptance
```
确认 `cam2_ok=0` 且 `ae_locked=0`（验证无伪锁），测完后**务必断电插回 CAM2**！

---

## 任务 3：双目亚光棋盘格实拍与真实内/外参标定（约 5 分钟）

> 这一步极其关键！拿到真实镜头的 `fx, fy, cx, cy, B, d_cx, dy_res` 后，我们就能彻底替换合成参数，实测真机高精度三维测量！

1. 准备一张平整的**亚光黑白棋盘格**（例如 A4 打印贴在硬纸板上，记录内角点数量如 `9x6` 和单个方格真实边长毫米数如 `24.0` mm）。
2. 将双目支架固定在桌面上（标定过程中切勿松动镜头或支架）。
3. 运行采集与标定工具（每次移动棋盘格摆好姿势后按 **`Enter`** 拍一张，拍满 **18–25 张**不同距离 0.4m–1.5m 与倾角后输入 **`c`** 自动执行 OpenCV 双目标定）：
```powershell
cd D:\FPGA\board_test_kit\03_calibration
python -s -B -u .\capture_calib_pairs.py --port COM9 --cols 9 --rows 6 --square-mm 24.0 --out-dir D:\FPGA\board_test_kit\results\03_calib_pairs
```
> 若你的棋盘格内角点不是 9×6 或方格边长不是 24mm，请修改 `--cols`、`--rows`、`--square-mm`。  
> 产物自动保存至 `results\03_calib_pairs\calib_real.json` 与所有原图。

---

## 任务 4：四距离实物纸箱 8 帧静态拍摄（供三维尺寸真机验收）

选一个规则硬质纸箱（如示波器盒/快递盒），先用直尺/卷尺准确量出真实 **长 L × 宽 W × 高 H（单位 mm）**。  
依次将纸箱摆放在距离摄像头约 **500mm / 1000mm / 2000mm / 3000mm** 处（桌面保持平整、可测正常光与弱光），运行：

```powershell
cd D:\FPGA\board_test_kit\04_box_measure
python -s -B -u .\capture_real_box.py --port COM9 --out-dir D:\FPGA\board_test_kit\results\04_real_boxes
```

按终端提示依次输入：
- 距离标签（如 `500`）
- 光照条件（`normal` / `bright` / `lowlight`）
- 卷尺实测 `L, W, H`（mm）
- 按 `Enter` 自动连续抓拍 **8 帧静止双目图**（保存原始 8 帧 + 8 帧平均图 + 元数据 `meta.json`），供恢复额度后同时对比单帧与 8 帧融合测量精度！

---

## 实测完成后如何交给 Antigravity 验收

确认 `D:\FPGA\board_test_kit\results\` 下已生成以下文件（详见 `results\ACCEPTANCE_CHECKLIST.md`）：
1. `results\02_com9_acceptance\com9_acceptance_report.json` + `sample_pair_sidebyside.png`
2. `results\03_calib_pairs\calib_real.json` + 标定图像
3. `results\04_real_boxes\<case>\meta.json` + 8 帧双目图

额度恢复后只需对我说：**“上板实测已跑完，请验收 `board_test_kit/results` 并继续 v6.1 冲刺”** 即可！
