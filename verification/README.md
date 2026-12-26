# 验证 · 如何复现和交接

[项目首页](../README.md)　·　[整机验证地图](v11_verify/README.md)　·　[上板工具](board_test_kit/README.md)　·　[实拍采集](teammate_field_kit/README.md)　·　[黄金模型](sim_python/README.md)

**先确认测试使用哪一类输入。** 算法单测使用合成几何，硬件仿真检查像素和控制。开发组回放需要本机数据，实板模式还要绑定当前的板卡、相机和接收端。每类结果分开报告。

## 新电脑先做的检查

以下命令在仓库根目录运行。第一条只需 Python 3 标准库，最后两条需要 Windows 64 位、项目的数值计算依赖和 MinGW-w64。命令不会加载板卡或读取实拍数据。

~~~powershell
.\OmniStereo.cmd check
.\OmniStereo.cmd prepare
python -s -B -X utf8 verification/v11_verify/test_station.py
~~~

| 要验证的改动 | 运行命令或入口 | 通过时能说明什么 |
|---|---|---|
| 仓库结构和已发布校验 | [check_layout.py](check_layout.py) | 7 份板级清单可定位，E97 的 58 个输入、相机和采集包 14 个依赖一致 |
| 旧回放来源 | `python -s -B -X utf8 verification/v11_verify/test_e97_archive.py` | 仅用公开源码，在内存中复原旧清单。前后任一清单增删或修改文件均拒绝。需 Python 3.9 及以上 |
| 换机采集 | `python -s -B -X utf8 verification/v10_verify/test_rig_v10.py` | 在临时目录复制采集包，验证位流摘要、合成帧、错序、缺帧、错误标注和损坏文件处理 |
| 自动建模和跟踪 | `python -s -B -X utf8 verification/v11_verify/test_automatic.py` 与 `python -s -B -X utf8 verification/v11_verify/test_studio_tracking.py` | 人工构造场景中的姿态、运动丢失、拒测和更新规则 |
| 网口与图像配对 | `python -s -B -X utf8 verification/v9_verify/test_depth_queue.py` 与 `python -s -B -X utf8 verification/v9_verify/test_pair_boundary.py` | Icarus Verilog 短仿真中的配对、报文 CRC、错包及丢失处理 |
| 界面消息和模型 | `node verification/v11_verify/test_live_reader.cjs` 与 `node verification/v11_verify/test_packing.cjs` | 帧接收、恢复和箱体装入的人工反例。另跑 `test_gauge.cjs` 需要 Playwright 和 Edge |
| 换机重建 E97 | `python -s -B -X utf8 verification/v11_verify/verify_source_checkout.py` | 只从当前 Git 索引提取依赖，验证 E97 组装、相机激励、工作站导入和本机库。修改后先暂存拟交付的文件 |
| 核心工程输入 | 见下方命令 | 对照已有配置校验 26 个构建输入及约束。没有执行 PDS 综合和布线 |

### 离线核对核心工程

在 PowerShell 中运行以下命令。第一条保留 `-StageOnly`，准备完输入便退出。下一步只接收本次生成的目录名。

~~~powershell
$folder = pwsh -NoProfile -File verification/v10_verify/run_pds.ps1 -StageOnly
if ($LASTEXITCODE -ne 0 -or !$folder) { throw '工程输入生成失败' }
$run = Split-Path -Leaf $folder
python -s -B -X utf8 verification/v10_verify/qualified_core.py $run
~~~

## 实板和数据

- [同机采集](teammate_field_kit/README.md) 的 01～05 是交给采集同伴的固定入口。提交只带允许公开的摘要，开发和盲测由各自保管人留存。
- [板上验收](board_test_kit/README.md) 涉及下载、串口、标定和长测试，按具体步骤选择。`results` 和 `results_v9` 内已有部分历史证据，新生成的现场记录由 Git 忽略。
- [工具路径与旧数据](../docs/REPOSITORY_LAYOUT.md) 解释为什么本机仍可能看见旧目录。仓库没有附带完整硬件会话，不能用旧记录证明刚做过实测。

## 旧版本对照

| 版本 | 主要内容 |
|---|---|
| [v11](v11_verify/) | 当前工作站、协议、建模和后续显示验证共用的入口 |
| [v19](v19_verify/README.md) | 运动姿态、静止精度、整机测速和原工位凭证。按无板、开发回放和实板三种条件选试验 |
| [v10](v10_verify/) · [v9](v9_verify/) | 物理配置、采集包、核心组装、帧配对与网口 |
| [v8](v8_verify/) · [v7](v7_verify/) | 早期实拍与纯几何验证 |
| [v6.1](v61_verify/) · [v6](v6_verify/) · [v5](v5_verify/) | 早期吞吐、帧契约和控制回归 |
| [v5 审核](v5_audit/) · [v4 审核](v4_audit/) · [架构复核](arch_review/) | 历史反例与基线复核 |
