# `pds_championship/` — PG2L200H 冲冠全链路 PDS 2025.2 综合评估工程

本目录用于将已完成 `iverilog -g2001` **100% 0 误差仿真闭环**的 11 模块纯硬件冲冠系统 [stereo_vision_top.v](../fpga_sys/stereo_vision_top.v) 完整送入紫光同创 **PDS 2025.2**，生成 `PG2L200H-6 FBB676` 官方资源（LUT6 / FF / BRAM36K / APM）、时序（$F_{\max}$ / WNS）与功耗报告，直接用于赛题技术设计报告。

## 一键综合命令（在 `D:\FPGA\pds_championship` 目录执行，或直接加 `-RunChampionshipSynth` 跑 `D:\FPGA\run_morning.ps1`）
```powershell
Set-Location D:\FPGA\pds_championship
& "D:\PDS_2025.2\PDS_2025.2-ads\bin\pds_shell.exe" -file build_championship.tcl
```

## 档位切换说明（[championship_synth_wrap.v](./championship_synth_wrap.v) 顶部参数）
- **默认保底通车档**：`IMG_W=640, IMG_H=480, DMAX=64`（约束 `100 MHz`，快速综合评估）
- **终极冲冠满血档（`OmniStereo-PG200`）**：改顶层参数为 `IMG_W=1280, IMG_H=720, DMAX=128`（双向 5 路径 7-bit SGM + 预存行最小边车 BRAM，约占 `~228 / 415` 块 36K BRAM ≈ 55%，全片零行为级除法器、零 2D BRAM 冲突）
- 所有引脚约束均严格对齐已实测通过的 `01_code/pds/sCPU.fdc` 真实管脚（`clk=D18`, `rstn=C22`, `key=C23`, `uart_tx=C24`, `uart_rx=B24`, `led[0..7]`）。
