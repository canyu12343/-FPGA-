# `/fpga_sys/` — 成员 A：FPGA 系统与硬件接口目录

本目录由**成员 A（FPGA 系统与硬件接口官）**独占维护，遵循 [PROJECT_PLAN.md](../docs/PROJECT_PLAN.md) §3 契约 1–3。

## 模块清单（全部通过 `iverilog -g2001` 0-error 仿真）
- `stereo_sync_align.v` + `tb_stereo_sync_align.v`：双目帧/行同步实时监测 + OV5640 VTS (`0x380E/0x380F`) 自动微调闭环追赶引擎（5 行偏差 -> 严格 `0` 行锁定）。
- `obstacle_5sector.v` + `tb_obstacle_5sector.v`：5 扇区深度直方图抗噪避障引擎 + **倒车雷达变频 PWM 蜂鸣器** + **机械臂 `$PICK` ASCII 串口引导帧**，末行延迟 `< 2 ms`（数拍完成）。
- `crc16_ccitt.v`：CRC-16/CCITT-FALSE（`0x1021`, `0xFFFF`）串行字节校验器。
- `udp_ipg_pacer.v`：千兆网令牌桶最小包间间隔（IPG）整形器，杜绝突发冲垮 PC 网卡丢包。
- `udp_packet_framer.v` + `tb_udp_packet_framer.v`：契约 3 UDP 双向协议成帧器（发图像行/3D避障状态 + 解析 PC 下发 `0x10` 在线校正 LUT 配置块并生成 `0x90` ACK）。
- `turbo_cmap_lut.v` + `hdmi_hud_quad.v` + `tb_hdmi_hud_quad.v`：**全模块零除法器**（2^N 位切分 720P 自动 2× 字库缩放 + 纯移位加 Double-Dabble BCD 寄存器化转换）256 级 Google Turbo 伪彩 LUT + 赛博朋克四分屏 HDMI OSD 仪表盘（含战术四角支架 `[ ]`、零额外 ROM 复用右侧实时 Turbo 色标尺、`OMNI-PG200 3D / 5P-BIDIR 128D` 遥测与 5 扇区雷达透视栏）。
- `stereo_vision_top.v` + `tb_stereo_vision_top.v`：**11 模块纯硬件 `OmniStereo-PG200` 全系统 SoC 顶层**（从双目 0 行锁相 -> 压缩 LUT 极线校正 -> 双向 5 路径 7b SGM + 引导补洞 -> 5 扇区避障 + TOP-4 CCL 3D 定位 -> 零除法器 HDMI HUD + UDP/IPG 双向成帧端到端联合闭环验证 `1536/1536 0 error`）。
