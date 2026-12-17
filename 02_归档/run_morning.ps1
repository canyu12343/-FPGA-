<#
.SYNOPSIS
    盘古 200 双目立体视觉项目 — 冲冠满血全自动验收 / 仿真 / PDS 综合脚本
.DESCRIPTION
    默认执行 Stage 1~2 (全套 Python 黄金模型/架构消融/上位机/12工况压测 + 13 组 Icarus Verilog 0-error 仿真)。
    可选开关:
      -Run01CodeBuild        : 重编 01_code + JTAG 烧录 + COM9 抓包零丢拍校验
      -RunChampionshipSynth  : 调用 PDS 2025.2 综合 11 模块冲冠顶层 pds_championship 并输出资源/Fmax/功耗报告
#>
param(
    [switch]$Run01CodeBuild,
    [switch]$RunChampionshipSynth
)

$ErrorActionPreference = "Continue"
$Root = "D:\FPGA"
$LogFile = Join-Path $Root "morning_run.log"
Start-Transcript -Path $LogFile -Force | Out-Null

function Assert-Ok($StepName, [bool]$Cond) {
    if (-not $Cond) {
        Write-Host "`n[ABORT] 阶段失败: $StepName (详见 $LogFile)" -ForegroundColor Red
        Stop-Transcript | Out-Null
        exit 1
    }
}

Write-Host "==================================================================" -ForegroundColor Cyan
Write-Host " 盘古 200 双目立体视觉 — OmniStereo-PG200 全栈验证 / 13 组仿真 / PDS 综合"
Write-Host " 开始时间: $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')"
Write-Host "==================================================================" -ForegroundColor Cyan

# ------------------------------------------------------------------------------
# Stage 1: Python 黄金模型、3D 测量、12 组工况压测与 Verilog-2001 静态检查
# ------------------------------------------------------------------------------
Set-Location $Root
Write-Host "`n[Stage 1] 运行 Python 黄金模型、3D 工作站自检、12 工况压测与 Verilog 静态检查..." -ForegroundColor Yellow
$pyScripts = @(
    @("D:\FPGA\sim_python\calib_and_lut.py", "--self-test"),
    @("D:\FPGA\sim_python\stereo_golden.py", "--self-test"),
    @("D:\FPGA\sim_python\arch_exploration.py", ""),
    @("D:\FPGA\sim_python\udp_loopback_sim.py", "--self-test"),
    @("D:\FPGA\host_pc\workstation_3d.py", "--self-test"),
    @("D:\FPGA\host_pc\command_center_server.py", "--self-test"),
    @("D:\FPGA\sim_python\contest_benchmark.py", ""),
    @("D:\FPGA\sim_python\lint_verilog.py", "")
)
foreach ($item in $pyScripts) {
    $script = $item[0]; $arg = $item[1]
    Write-Host "  -> python $script $arg"
    if ($arg) { & python $script $arg } else { & python $script }
    Assert-Ok "Python/Lint ($script)" ($LASTEXITCODE -eq 0)
}

# ------------------------------------------------------------------------------
# Stage 2: Icarus Verilog (-g2001) 运行全部 13 组 Self-Checking Testbench
# ------------------------------------------------------------------------------
Write-Host "`n[Stage 2] 运行 Icarus Verilog 全部 13 组 0-error 仿真对拍..." -ForegroundColor Yellow
$OssSuite = "D:\cerc01\oss-cad-suite"
if (-not (Test-Path (Join-Path $OssSuite "bin\iverilog.exe"))) {
    $OssSuite = "D:\Tool\oss-cad-suite"
}
$Ivr = Join-Path $OssSuite "bin\iverilog.exe"
$Vvp = Join-Path $OssSuite "bin\vvp.exe"
Assert-Ok "找不到 iverilog.exe" (Test-Path $Ivr)

$SimOut = Join-Path $Root ".sim_out"
New-Item -ItemType Directory -Force -Path $SimOut | Out-Null

$oldPath = $env:PATH
$oldTemp = $env:TEMP; $oldTmp = $env:TMP; $oldTmpDir = $env:TMPDIR
$env:PATH = (Join-Path $OssSuite "bin") + ";" + (Join-Path $OssSuite "lib") + ";" + $oldPath
$env:TEMP = $SimOut; $env:TMP = $SimOut; $env:TMPDIR = $SimOut

$tbSuites = @(
    @{ Name="tb_remap_bilinear";     Files=@("fpga_core\remap_bilinear.v", "fpga_core\tb_remap_bilinear.v") },
    @{ Name="tb_grid_lut_interp";    Files=@("fpga_core\grid_lut_interp.v", "fpga_core\remap_bilinear.v", "fpga_core\tb_grid_lut_interp.v") },
    @{ Name="tb_census5_box_64";     Files=@("fpga_core\census5_box_64.v", "fpga_core\tb_census5_box_64.v") },
    @{ Name="tb_phase2b_chain";      Files=@("fpga_core\ad_census7.v", "fpga_core\sgm_4path.v", "fpga_core\subpixel_lrc_med.v", "fpga_core\tb_phase2b_chain.v") },
    @{ Name="tb_championship_stereo";Files=@("fpga_core\ad_census7_opt.v", "fpga_core\sgm_4path_opt.v", "fpga_core\subpixel_lrc_med_opt.v", "fpga_core\hole_fill_guided.v", "fpga_core\tb_championship_stereo.v") },
    @{ Name="tb_hyperstereo_pg200";  Files=@("fpga_core\ad_census7_hyper.v", "fpga_core\sgm_4path_hyper.v", "fpga_core\subpixel_lrc_med_hyper.v", "fpga_core\hole_fill_guided.v", "fpga_core\tb_hyperstereo_pg200.v") },
    @{ Name="tb_omnistereo_pg200";   Files=@("fpga_core\ad_census7_omni.v", "fpga_core\sgm_5path_omni.v", "fpga_core\subpixel_lrc_med_omni.v", "fpga_core\hole_fill_guided.v", "fpga_core\tb_omnistereo_pg200.v") },
    @{ Name="tb_ccl_3d_locator";     Files=@("fpga_core\ccl_3d_locator.v", "fpga_core\tb_ccl_3d_locator.v") },
    @{ Name="tb_stereo_sync_align";  Files=@("fpga_sys\stereo_sync_align.v", "fpga_sys\tb_stereo_sync_align.v") },
    @{ Name="tb_obstacle_5sector";   Files=@("fpga_sys\obstacle_5sector.v", "fpga_sys\tb_obstacle_5sector.v") },
    @{ Name="tb_udp_packet_framer";  Files=@("fpga_sys\crc16_ccitt.v", "fpga_sys\udp_packet_framer.v", "fpga_sys\tb_udp_packet_framer.v") },
    @{ Name="tb_hdmi_hud_quad";      Files=@("fpga_sys\turbo_cmap_lut.v", "fpga_sys\hdmi_hud_quad.v", "fpga_sys\tb_hdmi_hud_quad.v") },
    @{ Name="tb_stereo_vision_top";  Files=@("fpga_core\grid_lut_interp.v", "fpga_core\remap_bilinear.v", "fpga_core\ad_census7_omni.v", "fpga_core\sgm_5path_omni.v", "fpga_core\subpixel_lrc_med_omni.v", "fpga_core\hole_fill_guided.v", "fpga_core\ccl_3d_locator.v", "fpga_sys\stereo_sync_align.v", "fpga_sys\obstacle_5sector.v", "fpga_sys\crc16_ccitt.v", "fpga_sys\udp_ipg_pacer.v", "fpga_sys\udp_packet_framer.v", "fpga_sys\turbo_cmap_lut.v", "fpga_sys\hdmi_hud_quad.v", "fpga_sys\stereo_vision_top.v", "fpga_sys\tb_stereo_vision_top.v") }
)

foreach ($tb in $tbSuites) {
    $vvpFile = Join-Path $SimOut ($tb.Name + ".vvp")
    Write-Host "  -> 编译与仿真 $($tb.Name)..."
    & $Ivr -g2001 -o $vvpFile @($tb.Files)
    Assert-Ok "iverilog 编译 $($tb.Name)" ($LASTEXITCODE -eq 0)

    $simLog = & $Vvp $vvpFile 2>&1 | Out-String
    Write-Host $simLog.TrimEnd()
    Assert-Ok "vvp 运行 $($tb.Name)" ($LASTEXITCODE -eq 0)
    $hasPass = ($simLog -match "PASS")
    $hasFail = ($simLog -match "FAIL")
    Assert-Ok "$($tb.Name) 断言结果" ($hasPass -and (-not $hasFail))
}
$env:PATH = $oldPath; $env:TEMP = $oldTemp; $env:TMP = $oldTmp; $env:TMPDIR = $oldTmpDir

# ------------------------------------------------------------------------------
# Stage 3 (可选): PDS 2025.2 综合 11 模块冲冠系统并输出 PG2L200H 资源/时序/功耗报告
# ------------------------------------------------------------------------------
$PdsShell = "D:\PDS_2025.2\PDS_2025.2-ads\bin\pds_shell.exe"
if ($RunChampionshipSynth) {
    Set-Location "D:\FPGA\pds_championship"
    Write-Host "`n[Stage 3-Champ] 调用 pds_shell.exe 综合 11 模块冲冠顶层 pds_championship..." -ForegroundColor Yellow
    Assert-Ok "找不到 pds_shell.exe" (Test-Path $PdsShell)
    & $PdsShell -file "build_championship.tcl"
    Assert-Ok "PDS 冲冠顶层综合 (build_championship.tcl)" ($LASTEXITCODE -eq 0)
    $srrC = Get-ChildItem "D:\FPGA\pds_championship" -Filter "*.srr" -Recurse -ErrorAction SilentlyContinue
    if ($srrC) {
        $sdmC = ($srrC | Select-String -Pattern "Sdm-2010" -ErrorAction SilentlyContinue | Measure-Object).Count
        Write-Host "  -> 冲冠顶层 Sdm-2010 冲突告警数: $sdmC" -ForegroundColor Green
    }
}

# ------------------------------------------------------------------------------
# Stage 4 (可选): 重编 01_code + JTAG 烧录 + 28s 开机串口零丢拍抓包验证
# ------------------------------------------------------------------------------
if ($Run01CodeBuild) {
    Write-Host "`n[Stage 4-01Code] 重编 01_code、烧录并抓取 28s 开机串口零丢拍校验..." -ForegroundColor Yellow
    Set-Location "D:\FPGA\01_code"
    Assert-Ok "找不到 pds_shell.exe" (Test-Path $PdsShell)
    & $PdsShell -file "pds/build_local.tcl"
    Assert-Ok "01_code PDS 编译" ($LASTEXITCODE -eq 0)

    $OutDir = "D:\FPGA\host_pc\uart_out"
    New-Item -ItemType Directory -Force -Path $OutDir | Out-Null
    $UartBin = Join-Path $OutDir "uart_clean.bin"
    $job = Start-Job -ArgumentList $UartBin { param($f) & "D:\FPGA\01_code\sim\capture_raw.ps1" -Seconds 28 -PortName COM9 -OutFile $f }
    Start-Sleep -Seconds 2
    & "D:\PDS_2025.2\PDS_2025.2-ads\bin\cdt_cfg.exe" -ip 127.0.0.1 -port 65510 -file "D:/FPGA/01_code/pds/prog_local.tcl"
    Receive-Job -Wait -AutoRemoveJob $job | Out-Null
    & python "D:\FPGA\host_pc\uart_viewer.py" $UartBin --out-dir $OutDir --require-clean-disp
    Assert-Ok "uart_viewer 零丢拍检查" ($LASTEXITCODE -eq 0)
}

Write-Host "`n==================================================================" -ForegroundColor Green
Write-Host " 全流程执行完成! 完整日志: $LogFile"
Write-Host " 结束时间: $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')"
Write-Host "==================================================================" -ForegroundColor Green
Stop-Transcript | Out-Null
