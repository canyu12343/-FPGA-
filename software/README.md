# 软件 · 运行工作站与开发回放

[项目首页](../README.md)　·　[程序调用关系](host_pc/README.md)　·　[操作手册](../docs/V11_CONTEST_STUDIO.md)　·　[路径对照](../docs/REPOSITORY_LAYOUT.md)

**先试分拣**　下载完整仓库后，双击 `sorting_demo/index.html`，或在根目录执行 `.\OmniStereo.cmd sort`。可连播 5 件、手填三边和打印分区牌。[样例去向和实物准备](sorting_demo/README.md)列出每个尺寸、摆法及复核原因。此模式无须编译，没有相机和收货权限。

Windows 下双击根目录的 [OmniStereo.cmd](../OmniStereo.cmd)，或者在仓库根目录用 PowerShell 执行以下命令。`check` 只校验已公开的文件，`prepare` 会编译本机接收与几何库。

~~~powershell
.\OmniStereo.cmd check
.\OmniStereo.cmd prepare
~~~

准备计量库需要 64 位 Windows、项目 Python 环境和 MinGW-w64。找不到编译器时，将当前终端的 `PG200_MINGW` 指向包含 `g++.exe` 的目录。首次编译需等待，之后复用通过校验的库。更多准备步骤见 [E97 重建说明](../docs/V11_SAME_CAMERA_BUILD.md)。

## 选择工作模式

| 命令参数 | 实际入口 | 使用条件 |
|---|---|---|
| `review` | [走廊开发组回放](launchers/Open_Corridor_Review.cmd) | 本机保存了授权的开发素材、对应标定和接收证据，默认网页端口 18616 |
| `live` | [现场工作站](launchers/Open_Contest_Studio.cmd) | 本机已绑定板卡。OSC9、OSR1、OSR2 共用 UDP 52010，默认网页端口 18615 |
| `bench` | [端到端实测](../verification/v19_verify/README.md) | 单独运行一分钟。须退出接收程序，COM9 空闲。额外依赖 Node、Playwright 和 Edge |
| `confirm` | [只读复核](../verification/v19_verify/selection.py) | 原工位更新接收程序后核查当前链路。不会改变板上程序 |
| `metric` | [经典计量工作站](launchers/Open_Metric_Station.cmd) | 与 `live` 共用接收端口。先退出另一个接收器，再开启本模式 |
| `eyes`、`model` | [双目取景](launchers/Open_Stereo_Eyes.cmd) 和 [包裹模型](launchers/Open_Parcel_View.cmd) | 先开 `metric`。两窗口复用已运行的经典工作站 |
| `restore` | [SRAM 恢复](launchers/Restore_PG200_SRAM.cmd) | 仅供已有核验记录的匹配工位。手动输入命令并确认才会写入，会中断板端现有输出 |

例如 `.\OmniStereo.cmd live` 打开实时测量台。只想核查命令可运行 `.\OmniStereo.cmd --dry-run`，不会启动硬件或服务。回放和实时入口分开，新克隆没有本机原始画面。

## 排查顺序

1. 启动失败先看终端最后一条错误。若缺本机校验库，先运行 `prepare`。已有库校验失败时保留报错和本机环境信息。
2. 实时接收缺帧，先核对实板固件、绑定、UDP 占用和帧号。用独立窗口统计完整帧，页面重绘次数单独统计。
3. 只有一个面或目标移出画面时，先检查双眼证据和结果是否及时失效。参见 [定位与测量](../docs/V17_MODEL_AND_MOVEMENT.md)。

[启动脚本目录](launchers/) 保存六个入口的实际参数。[主程序和算法](host_pc/) 负责接收、几何计算和界面。[验证目录](../verification/README.md) 提供不用连接板卡的回归命令。
