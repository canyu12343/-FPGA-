# OmniStereo-PG200

**双目立体视觉与三维实时测量系统**

第十一届全国大学生集成电路创新创业大赛 · 紫光同创杯 · 方向一

[**最近改了什么**](CHANGELOG.md)　·　[逐条查提交](docs/history/README.md)　·　[文档导航](docs/README.md)　·　[队友协作](.github/CONTRIBUTING.md)　·　[实测结果](docs/V18_STATION_REVIEW.md)

两只 OV5640 同步观察桌面或地面的纸箱。盘古 200 在板上校正双目图像、计算视差和可信度。上位机把同一帧里的观测投影到三维空间，估计位置、长宽高与体积。看不清厚度时，可单独核对可见面与像素距离。

> **2026-12-25 交接** · 本次只整理文档、历史报告与协作入口。已在用的工程路径、启动方式、板端配置和采集安排不变。旧报告按[原文件名](docs/reports/README.md)查找。无需因这次更新重烧板卡或补拍。

## 先选你的任务

| 我想做什么 | 从哪里开始 | 使用前确认 |
|---|---|---|
| 看现场工作站 | [Open_Contest_Studio.cmd](Open_Contest_Studio.cmd) · [操作说明](docs/V11_CONTEST_STUDIO.md) | 整机固件、标定与本机接收配置匹配。OSC9 使用 UDP 52010，网页默认 18615 |
| 看走廊开发回放 | [Open_Corridor_Review.cmd](Open_Corridor_Review.cmd) · [回放对照](docs/V17_WORKSTATION_AND_MOTION.md) | 需要授权电脑上的 E97 开发组及核验记录，网页默认 18616。公开仓库不提供这批实拍原图 |
| 帮忙采集 | [同机换电脑采集手册](teammate_field_kit/README.md) | 确认 Issue 分工，按 01～05 顺序。OSV8 原图使用 UDP 52008 |
| 换电脑重建整机 | [E97 源码重建](docs/V11_SAME_CAMERA_BUILD.md) · [固件选择](pds_board_vga64/README.md) | 先核对同一套双摄、分辨率与网卡绑定。采集和整机测量走不同路径 |
| 复核自动建模与误差 | [算法与证据](docs/V17_MODEL_AND_MOVEMENT.md) · [验证入口](docs/v11_verify/README.md) | 区分开发实拍、硬件仿真、独立盲测。拒测和空地误报单独记录 |

在 Windows 上先把仓库拉到本地。点击表格中的 `.cmd` 链接可以查看脚本内容，实际运行时双击本地文件。

~~~powershell
git clone https://github.com/canyu12343/-FPGA-.git
~~~

已有副本请按[同步说明](.github/CONTRIBUTING.md#同步自己的副本)操作。克隆代码即可阅读设计、测试和历史证据。执行实板、仿真或开发回放前，再按对应手册准备依赖。

## 一帧数据如何变成尺寸

| 环节 | 负责的工作 | 排查入口 |
|---|---|---|
| 双 OV5640 与 PG2L200H-6 FBB676 | 帧配对、网格校正、AD-Census、五路径 SGM、ZNCC11 亚像素精化 | [匹配内核](fpga_core/README.md) · [系统顶层](fpga_sys/README.md) |
| FPGA → HDMI OUT → 副屏 | FPGA 独立产生取景或视差画面，取决于当前固件。电脑不转发视频 | [直连实屏](docs/V16_DIRECT_PANEL.md) · [V17 深度候选](docs/V17_DIRECT_DISPLAY.md) |
| FPGA → 千兆网 → PC | 接收和核对帧号、原生视差与可信度。E99 还可传输片上 XYZ | [协议与固件](pds_board_vga64/README.md) · [片上点云](docs/reports/board/V12_HW_XYZ.md) |
| PC 工作站 | 从双眼轮廓、支撑平面和 Q6 观测求解几何，显示点云、可见边和估计尺寸 | [源码地图](host_pc/README.md) · [光学与几何实验](docs/reports/README.md) |

当前整机资料中，VGA 为 640 × 480，D96 表示 96 个视差候选，Q6 表示视差有 6 位小数。每码 1/64 像素是编码步长，物理误差另用尺量验证。

## 当前能证明什么

| 已有记录 | 结果 | 结论适用范围 |
|---|---|---|
| [副屏彩色双目](docs/V16_DIRECT_PANEL.md) | 每眼约 **42.03 FPS**，扫描 60 Hz | 实屏稳定的独立取景版关闭了完整深度和网口输出 |
| [整机深度接收](docs/V18_STATION_REVIEW.md) | E97 在 120 秒窗口实收 **29.933 FPS**。另一次高帧率深度版约 **16.34 FPS** | 两次试验配置不同，尚未证明完整深度、测量、直连副屏能同时持续达到 30 FPS |
| [走廊实拍开发组](docs/V17_MODEL_AND_MOVEMENT.md) | 有箱 **19/21** 输出模型，空地 **0/6** 误报 | 10 组有完整尺量，三边同时过线 **2/10**，再含体积和中心距为 **0/10**。有重复摆位 |
| [下一轮验收](docs/V19_PROGRESS.md) | 关注自动建模等待、移箱撤销、分距离精度和连续整帧 | 团队目标与实测结果分开，未见集和正式盲测不能用于调参 |

## 工程目录

| 方向 | 代码与资料 |
|---|---|
| 立体算法与系统 | [fpga_core](fpga_core/) · [fpga_sys](fpga_sys/) · [sim_python 黄金模型](sim_python/README.md) |
| PDS 与板卡 | [pds_board_vga64 实板工程](pds_board_vga64/) · [pds_championship 评估工程](pds_championship/README.md) |
| PC 与验证 | [host_pc](host_pc/) · [board_test_kit](board_test_kit/README.md) · [teammate_field_kit](teammate_field_kit/) |
| 计划与证据 | [docs](docs/README.md) · [按专题找报告](docs/reports/README.md) · [按变更找提交](CHANGELOG.md) |
| 参考资料 | [01_code 原始只读基线](01_code/) · [04_硬件资料](04_硬件资料/) · [05_厂家参考](05_厂家参考/) |
| 历史快照 · 仅供追溯 | [02_归档](https://github.com/canyu12343/-FPGA-/tree/c782354668841f464c2ea6105f896cf2d8ef266f/02_归档/) · [03_输出](https://github.com/canyu12343/-FPGA-/tree/c782354668841f464c2ea6105f896cf2d8ef266f/03_输出/) |

<details>
<summary>上一代启动器与恢复工具</summary>

- [Open_Metric_Station.cmd](Open_Metric_Station.cmd) 启动旧工作站。默认网页端口 18613，见[旧版现场流程](docs/V11_LIVE_CHAIN.md)。勿与另一接收器同时占用 UDP 52010。
- [Open_Stereo_Eyes.cmd](Open_Stereo_Eyes.cmd) 和 [Open_Parcel_View.cmd](Open_Parcel_View.cmd) 分别用于取景和纸盒查看，依赖相应本机工作站。见[取景与建模说明](docs/V11_FIELD_PARCEL.md)。
- [Restore_PG200_SRAM.cmd](Restore_PG200_SRAM.cmd) 会在确认后替换板上易失配置并中断当前输出。只在相应硬件与本机配置均匹配时使用。

</details>

## 参与协作

从[已有 Issues](https://github.com/canyu12343/-FPGA-/issues)确认任务，在独立分支完成并提交 Pull Request。按[交接规范](.github/CONTRIBUTING.md)写明改动、验证、失败项和队友操作。原始实拍、盲测标签、私有标定、个人网卡信息和本地生成物留在团队指定环境。
