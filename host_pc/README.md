# `/host_pc/` — 成员 C：PC 上位机与串口/UDP 可视化工具

本目录存放 PC 端上位机工作站与 Phase 0 串口盲测解码脚本，仅依赖本机已安装的 `numpy` / `cv2` / `PIL` / `scipy` / `matplotlib` / `tkinter`（无 `open3d`/`pyserial` 依赖）。

## 工具清单
- `uart_viewer.py`：解码 `capture_raw.ps1` 抓取的串口 `.bin`（提取 `THUMB-CAM1` / `THUMB-CAM2` / `THUMB-DISP`），输出对比 PNG 与零 `0xFF` 丢拍健康报告。
- `uart_live_viewer.py`：基于 `tkinter + PIL.ImageTk` 的无 `cv2.highgui` 依赖实时串口看图 GUI（支持一键 `[R]` JTAG 触发重抓、`Auto Loop` 自动连拍与暗光自动增亮，兼容 `--self-test` 离线回放）。
- `workstation_3d.py`：3D 实时测量与点云工作站：
  - 契约 3 UDP 实时收包、CRC16 校验与帧同步对齐；
  - 16-bit `U7.4` 深度图多套伪彩色切换、保边双边亚像素去阶梯与鼠标点选毫米深度读数；
  - **双模式赛题演示切换**：物流精测 + 机械臂引导模式 / 具身 5 扇区极坐标雷达避障模式；
  - **RANSAC 自动扣桌面平面 + 2D 惯量矩 PCA 定向包围盒（任意水平旋转角 L/W/H）+ 栅格高度积分估算异形件体积**；
  - 一键在线棋盘格标定与 `0x10` 压缩 LUT 热更新 UDP 下发；
  - 内置 `--self-test` 模式全自动校验旋转方盒、异形抛物面、UDP 帧重组与 `0x10` LUT 环回。
