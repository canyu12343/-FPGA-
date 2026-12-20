# OV5640 双目实拍交接

请下载 [teammate_field_kit.zip](teammate_field_kit.zip)，完整解压到**新的空目录**，例如 `D:\PG200_field`。不要覆盖旧采集目录。解压根目录同时包含 `teammate_field_kit`、`host_pc`、`docs` 和 `.sim_out` 等文件夹。请保留整个目录树。单独复制采集脚本会缺少网口接收器和位流校验证据。

## 开始前

1. Windows 电脑安装 PowerShell 7、Python 3 和 NumPy、OpenCV。使用同一 Python 环境。若缺依赖，可在虚拟环境中执行 `python -m pip install numpy opencv-python`。下载位流需要 PDS 2025.2 及配套下载器，工具路径见 [bench.ps1](../docs/v9_verify/bench.ps1)。
2. 用 Cat6 直连开发板和电脑，确认协商速率 **1.0 Gbps**。仅将实验网卡设为 `192.168.77.1/24`，网关和 DNS 留空。板端为 `192.168.77.2`，接收 UDP 52008。采集使用 **OSV8** 原图协议，HDMI 屏可选。
3. 在解压根目录打开 PowerShell 7，逐步执行。下列 Check 只校验文件和查看网卡。

~~~powershell
pwsh -NoProfile -File .\docs\v9_verify\bench.ps1 -Mode Check
~~~

确认 Check 通过、目标为单块 PG2L200H、网络已隔离后，如板上还没有运行对应的原图固件，执行一次下方命令。Load 会替换 SRAM 中的程序，不写 Flash。已加载同一镜像时可直接预览。

~~~powershell
pwsh -NoProfile -File .\docs\v9_verify\bench.ps1 -Mode Load -IsolatedCable
~~~

松开测试按键，等待相机稳定。单独运行预览，遮挡左眼确认顺序，用文字检查正像。等待预览退出后再采集，避免同时占用 52008。若眼序确实反了，标定和实拍命令都加 `-SwapLR`。

~~~powershell
pwsh -NoProfile -File .\docs\v9_verify\bench.ps1 -Mode Live -Seconds 15 -Preview
~~~

## 按原清单采集

从解压根目录依次运行以下三条。第一步输入用尺子实测的单格边长，单位 mm。相机、分辨率、镜头和安装位置全程固定。请按[拍摄手册中的距离与分组表](TEAMMATE_FIELD_MANUAL.md)执行。

~~~powershell
pwsh -NoProfile -File .\teammate_field_kit\run_1_calib_capture.ps1 -Mode osv8
pwsh -NoProfile -File .\teammate_field_kit\run_2_box_capture.ps1 -Mode osv8
pwsh -NoProfile -File .\teammate_field_kit\run_3_check_captured_data.ps1
~~~

- **棋盘格**用 9×6 内角点，20–25 个姿态，净有效对至少 15。VGA 双目 RMS 应不超过 0.35 px，基线 27.5–33 mm，方向正确，审核为 PASS。
- **空桌与实物**拍 2–3 组空桌，以及分布在 0.35–0.5、1、2、3 m 的 10 组开发和 15 组盲测。每组静止拍 8 对。填写实测长宽高、到箱体中心的实测距离、姿态、光照和材质。长度单位为 mm。
- **先交开发包**。保留 `captures/calib_*`、`captures/boxes_*/empty_*`、`captures/boxes_*/box_dev_tune_*` 的原目录层级，以及 `audit_runs/<时间戳>/CAPTURE_AUDIT_REPORT.md`。查看是否有异常和缺组，退出码不能代替报告。自检默认跳过盲测，报告中的盲测数不代表实际采集量。没有外部数据集不影响现场采集。
- **盲测独立封存**。`box_blind_eval_*` 的图像与尺寸留给保管人，等算法和参数冻结后再交付。不要把采集目录推入 Git。

出现超时先检查双眼原图是否稳定、眼序、网卡实际协商速率和端口占用。COM9 同步诊断、OSV9 和 OSC9 深度固件均不能替代本包的原图固件。
