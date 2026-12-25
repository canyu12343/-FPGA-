# 仓库迁移与旧路径对照

[项目首页](../README.md) · [逐次变更](../CHANGELOG.md) · [历史提交](history/README.md) · [协作与更新](../.github/CONTRIBUTING.md)

## 拉取后先做什么

已有副本先运行 `git status -sb`。请先保存自己的源码改动，保留本机实拍和实验记录。如果修改过老目录里的个人文件，先在仓库外备份它们。主线工作区干净、分支没有分叉时，再从仓库根目录执行以下命令。

~~~powershell
git pull --ff-only origin main
.\OmniStereo.cmd check
.\OmniStereo.cmd --dry-run
~~~

`check` 只读公开文件，`--dry-run` 打印八个可选动作。需要在新电脑上跑测量程序的队友再运行 `.\OmniStereo.cmd prepare`。它在 `.sim_out` 中生成本机库，不会下载固件。完成目录迁移本身无需烧板、重标定或补拍。

## 去哪里找文件

| 以前 | 现在 | 接手动作 |
|---|---|---|
| `fpga_core/`、`fpga_sys/` | [hardware/fpga_core](../hardware/fpga_core/) · [hardware/fpga_sys](../hardware/fpga_sys/) | 更新 IDE 源码路径。相机、匹配和系统顶层按原文件名查找 |
| `pds_board_vga64/`、`pds_championship/` | [实板工程](../hardware/pds_board_vga64/) · [核心评估](../hardware/pds_championship/) | 按新入口生成新工程。旧工程中保存的绝对路径不会自动改写 |
| `host_pc/` | [software/host_pc](../software/host_pc/) | 自己写的工具如设置了 `PYTHONPATH`，同步指向新目录 |
| `Open_*.cmd`、`Restore_PG200_SRAM.cmd` | [OmniStereo.cmd](../OmniStereo.cmd) · [原脚本目录](../software/launchers/) | 重建桌面快捷方式。见[六种启动用途](../software/README.md) |
| `sim_python/` | [verification/sim_python](../verification/sim_python/) | 重新生成的仿真向量与台架从同一新路径读取 |
| `board_test_kit/` | [verification/board_test_kit](../verification/board_test_kit/) | 通过新脚本做板卡验收。公开的历史记录随仓库迁移 |
| `teammate_field_kit/` | [verification/teammate_field_kit](../verification/teammate_field_kit/) | 同机采集仍用 01～05。新采集写在新工具目录下 |
| `docs/v*_verify/`、`docs/v*_audit/`、`docs/arch_review/` | [verification](../verification/README.md) | 版本目录名保留。例如 `docs/v11_verify/test_station.py` 现为 [verification/v11_verify/test_station.py](../verification/v11_verify/test_station.py) |
| `04_硬件资料/`、`05_厂家参考/` | [docs/datasheets](datasheets/) · [hardware/vendor](../hardware/vendor/) | 先按板型查手册，再按模块查例程 |
| `02_归档/`、`03_输出/` | [旧样例 371 个文件](https://github.com/canyu12343/-FPGA-/tree/c782354668841f464c2ea6105f896cf2d8ef266f/02_归档) · [早期输出 27 个文件](https://github.com/canyu12343/-FPGA-/tree/c782354668841f464c2ea6105f896cf2d8ef266f/03_输出) | 不再纳入当前分支，历史副本可从固定提交读取 |
| `01_code/` | [原始基线](../01_code/) | 保持只读，路径和 Git 树对象均保留 |

## 为什么有些旧名字仍会出现

- **板级输入清单** 以仓库根目录为起点。E97 装配清单和原采集 ZIP 内部仍记录发布时的逻辑名称，由装配器从新路径读取，继续校验原始摘要。不要手工搜索替换已经冻结的清单。
- **PDS 和仿真临时目录** 有独立的内部结构。构建脚本从现用目录复制源码，进入快照后按原清单工作。较早的 Tcl 或上板脚本仍约定 `D:\FPGA` 和 Windows 工具链，运行前先读相应手册。
- **私有数据** 不在公开仓库。`.sim_out/`、`datasets_external/`、以前的 `teammate_field_kit/captures/` 以及旧的 `board_test_kit/results_v10/`、`results_v11/` 等仍留在原机器。新工作站继续从原位置找本机接收与回放证据。旧采集不会自动导入新的采集批次。
- **证据核对** 旧报告里标为“本机”的文件只在当时保留它们的电脑上可用。实拍、盲测、网卡和固件绑定不随代码同步。历史复核需要当时的脚本或带哈希记录时，使用对应[提交快照](history/README.md)，不要改摘要凑通过。

## 旧脚本找不到文件时

先看当前命令是否通过新入口启动。自写脚本或外部任务需要同步更新相对路径。确需复核旧版时，可在仓库根目录查看单个旧文件，例如 `git show c782354:Open_Contest_Studio.cmd`。不要在当前工作区覆盖新入口。

## 换机复验记录

2026-12-25 对[迁移提交 `188bc52`](https://github.com/canyu12343/-FPGA-/commit/188bc52d512a2e3fdcdec130b2cefd3c84cb91a6)做了两种隔离检查。第一种从 Git 索引只检出 1,845 个重建依赖，E97 在模拟接收地址下完成组装、校验、引脚激励准备和本机库加载。第二种在同一台 Windows 电脑的另一个空目录检出除只读基线外的 2,747 个文件，没有复制旧缓存，也没有导入实拍资料。

| 复验 | 结果 | 覆盖 |
|---|---|---|
| 目录和启动 | 通过 | 从仓库外调用菜单，检查入口映射、14 个采集包依赖、58 个 E97 源输入和 7 份板级清单。输入未知动作会退出 |
| 工作站与采集 | 5/5 | `test_camera_status.py`、`test_rig_v10.py`、`test_station.py`、`test_automatic.py`、`test_studio_tracking.py`。先执行 `prepare`，核对单面拒测、两眼几何、运动和故障恢复 |
| 数字电路短测 | 4/4 | `test_detail_words.py`、`test_rank.py`、`test_pair_boundary.py`、`test_depth_queue.py`。另用 `test_grid_commit.py tb_udp_packet_framer` 核对参考报文和 LUT 应答 |
| 界面与协议 | 7/7 | `test_caliper.cjs`、`test_cloud_luma.cjs`、`test_gauge.cjs`、`test_live_reader.cjs`、`test_metric_wire.cjs`、`test_packing.cjs`、`test_viewguide.cjs`。界面使用隔离的无头浏览器和模拟输入 |
| 工程准备 | 通过 | V10 用 `-StageOnly` 对照 26 项输入、配置、时序约束和 Tcl。E97、E98、E99 均完成源码组装与校验 |

旧版工作站曾复用已有的 `q6_regions` 和 `q6_witness` 动态库，空目录缺库时会在单面测试中拒绝处理。现在 `prepare` 负责构建并加载两项依赖。旧版核心工程也曾因 Windows 行尾转换与临时快照路径不同而校验失败，现在仍使用原配置的摘要核对。

这些结果证明所列离线路径可复现。复验使用同一台开发电脑和已有工具链，未在第二种操作系统或另一台电脑实测。没有重新做 PDS 综合、布局布线、烧板、实拍或盲测。实际设备的帧率与尺寸精度继续以[实测报告](V18_STATION_REVIEW.md)为准。复现命令见[验证入口](../verification/README.md)。
