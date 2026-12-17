# 综合脚本

全部路径都是**相对 `比赛相关/pds/`** 的：

```
rtl        -> ../rtl
CPU 四个文件 -> ../sCPU/rtl      (cpu_core / uart / gpio / pll45_ip)
DDR3 IP    -> ../ip_ddr3
约束       -> ../constraints/sCPU.fdc
```

所以在 `比赛相关/pds/` 目录下执行：

```
pds_shell.exe -file build_full.tcl
```

`build_i2c.tcl` / `build_vis.tcl` / `build_cam.tcl` 是 P0/P1 各阶段的中间构建，
`ddr3_probe.tcl` 是 DDR3 IP 的可行性探测（只综合 IP，用于确认它能进我们的流程）。
