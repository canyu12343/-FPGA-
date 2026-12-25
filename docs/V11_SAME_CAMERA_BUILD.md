# 在另一台电脑从源码重建 E97

用途是同一块 PG2L200H-6 FBB676、同一对镜头、原位置与方向、原 640 × 480 模式，在独立的一台 Windows 上重新构建整机和测量工作站。机器网卡地址由新工程读取后写入本机工作目录。只复用已经提交的[同机标定](../verification/teammate_field_kit/same_rig/calib_640x480.json)，不需要复制本机的 SRAM 文件、照片、密钥、旧 PDS 工程、历史运行目录或诊断数据。已经发给队友的原始双目采集流程保持原样，采集人员无需为了这个测量分支重做任务。

更换镜头、拆开支架、变焦或更改相机读取窗口会使同机标定失效。首个关键动作是在开测前用棋盘格检查实际画面竖直残差和量尺，不能用代码一致性替代光学检查。当前入口仅支持这组既有标定。独立新采集的标定还需重新核验行缓存、DVP、硬件绑定以及量测。

## 来源与检查点

- [源码清单](../hardware/pds_board_vga64/contest_v11/same_camera/assembly.json)仅登记 Git 中的工程路径和校验值。保留 58 个文件的原始行尾。[差异](../hardware/pds_board_vga64/contest_v11/same_camera/apply.diff)对 8 份旧单元施加完整的源码修改，要求原文和生成物的摘要都正确。网卡使用单独的模板绑定。所有修改发生在隔离输出内，不写回通用 RTL。
- [工程生成](../verification/v11_verify/portable_e97.py)从公开标定重新投影出 10168 字节校正网格，重算逐行提交计划、六级配置身份、校正表 ROM、VGA 参数和 IPv4 校验和。最终 56 个 Verilog 单元，加头文件、两个 ROM、约束及 TCL，共 61 个输入。上位机使用同一份配置构造接收器。
- [原实验室与重建工程对照](../verification/v11_verify/test_portable_e97.py)实测把两处 ROM 目录换回后，61 个输入逐字节相同，网格、相机和身份一致。替换接收端只允许 MAC 文件发生变化，其余 60 项不变。7 项错误输入均拒绝。
- [独立目录演练](../verification/v11_verify/verify_source_checkout.py)只取 Git 索引中的必要源码、校验值和同机标定，不拷贝历史工程。首次演练发现少选了标定检查模块，修正清单后用 1181 个文件完成整板展开、DVP 源码准备、原生库编译、双摄光学输入重建和工作站导入。当前演练在同一台电脑的新目录里执行，测试网口地址仅为占位符。它不证明另一台电脑已经连板。
- [引脚验证](../verification/v11_verify/portable_pins.py)在自己的工程中重新编译双 DVP 模型，用合成场景测试正常帧和第 479 行坏行。完整输出必须逐帧命中[合成像素与显示摘要](../hardware/pds_board_vga64/contest_v11/same_camera/expected.json)，并检验接收地址、IP 校验和、FCS、硬件候选、时间戳与代次。恢复规则见[坏行复核](reports/board/V11_FRAME_RECOVERY.md)。新建目录的第 2 种子工程已独立跑通这两组输入，正常组收齐 8000 包，末行损坏组收到 7953 包并拒绝其中的 1553 包前缀。完整帧为 4、5、7、8。运行时不读取答案表来产生尺寸。
- [布线门禁](../verification/v11_verify/rebuild_gate.py)要求五时钟、多角时序和 24 个队列指针同步触发器合格。外设时序尚需真实板级数据。台架旧目录、旧结果或其他电脑生成的文件都不能替代当前工程的签核。

## 使用步骤

在仓库根目录的 PowerShell 7 中运行。建议目录使用 ASCII。安装 PDS 2025.2、64 位 Python、NumPy、SciPy、OpenCV、OSS CAD Suite、MinGW-w64。已有测试环境可沿用本机默认路径。其他机器将环境变量 `PG200_OSS` 设为 OSS CAD Suite 根目录，`PG200_MINGW` 设为 MinGW 的 bin，`PG200_PDS` 设为 PDS 中包含 pds_shell.exe 与 cdt_cfg_shell.exe 的 bin。命令不负责安装软件、改网卡、改路由或开放防火墙。

~~~powershell
# 源码演练可离线执行，不需要开发板
python -s -B -X utf8 verification/v11_verify/verify_source_checkout.py
python -s -B -X utf8 verification/v11_verify/prepare_station.py --kernels-only
Get-NetAdapter -Physical | Format-Table ifIndex,Name,Status,LinkSpeed,FullDuplex
~~~

实际构建要求专用有线口已经千兆全双工连接，IPv4 为原协议支持的两个直连网段之一，只有一个地址且没有默认网关。选择真实的接口号，以下命令不保存网卡参数到 Git。不要直接运行演练目录中的内容。

~~~powershell
$nic = [int](Read-Host '输入直连板卡的有线网卡 ifIndex')
$file = 'verification/v11_verify/same_camera.ps1'
$run = pwsh.exe -NoProfile -File $file -Interface $nic -Action Stage -Seed 2
if ($LASTEXITCODE -or $run -notmatch '^rebuild_\d{8}_\d{6}_\d{6}_s[123]$') { throw '检查生成日志' }
$run
# 各步骤使用同一个编号，失败即停止
foreach ($step in 'Pins','Route','Report','Preflight') {
    pwsh.exe -NoProfile -File $file -Interface $nic -Run $run -Action $step
    if ($LASTEXITCODE) { throw "失败 $step" }
}
~~~

以上不执行烧录。`Route` 占用 PDS，不要并行启动。确认接收端已退出、目标板接在独立网口、只有一台 PG200 和一根下载器后，手动执行下一步。仅配置易失 SRAM。确认串口对应板上的 CP210x。

~~~powershell
pwsh.exe -NoProfile -File $file -Interface $nic -Run $run -Action Load -IsolatedCable
if ($LASTEXITCODE) { throw '下载未确认' }
$wired = Read-Host '输入刚才输出路径末尾的 wired_ 会话编号'
$uart = Read-Host '输入板上 USB UART 的 COM 名称'
python -s -B -X utf8 verification/v11_verify/bringup.py $wired --uart $uart --seconds 35 --activate
if ($LASTEXITCODE) { throw '相机和整机数据未通过' }
.\OmniStereo.cmd metric
~~~

成功的整机实流才可更新本机活动配置。工作站不允许回退到合成画面或 PC 立体匹配。电源断开后须重新下载同一份通过验证的 SRAM 镜像。相机和三维测量分别验收，读数必须按[独立量尺流程](reports/studio/V11_RULER.md)留存。
