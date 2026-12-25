$ErrorActionPreference = "Stop"
Set-Location (Join-Path $PSScriptRoot "../..")
$env:PATH = "D:\cerc01\oss-cad-suite\bin;D:\cerc01\oss-cad-suite\lib;" + $env:PATH
$d=New-Item -ItemType Directory -Force .sim_out/arch_review_1216
$env:TEMP=$env:TMP=$env:TMPDIR=$d.FullName
iverilog -g2001 -s tb_review -o "$d/review_fast.vvp" verification/arch_review/tb_review.v hardware/fpga_core/ad_census7_omni.v hardware/fpga_core/subpixel_lrc_med_omni.v hardware/fpga_core/ccl_3d_locator.v hardware/fpga_sys/stereo_sync_align.v hardware/fpga_sys/obstacle_5sector.v hardware/fpga_sys/udp_packet_framer.v hardware/fpga_sys/crc16_ccitt.v
if ($LASTEXITCODE -ne 0) {throw "Compilation failed"}
vvp "$d/review_fast.vvp"
if ($LASTEXITCODE -ne 0) {throw "Simulation failed"}

