$ErrorActionPreference='Stop'
Set-Location (Join-Path $PSScriptRoot "../..")
$env:PATH="D:\cerc01\oss-cad-suite\bin;D:\cerc01\oss-cad-suite\lib;"+$env:PATH
$d=New-Item -ItemType Directory -Force .sim_out/v5_audit
$env:TEMP=$env:TMP=$env:TMPDIR=$d.FullName
$u='hardware/pds_board_vga64/live_uart_dual'
iverilog -g2001 -s tb_ccl_limits -o "$d/lim.vvp" verification/v5_audit/tb_ccl_limits.v hardware/fpga_core/ccl_3d_locator.v
if($LASTEXITCODE){throw 'CCL compilation'}
vvp "$d/lim.vvp"
$tb="$u/sim/tb_ov5640_dual_init_sync.v"
(Get-Content -Raw -Encoding utf8 $tb).Replace('assign sda[2] = sda2_drv','assign sda[2] = 1')|Set-Content -Encoding ascii "$d/nack.v"
foreach($t in $tb,"$d/nack.v"){
 Write-Output $t
 iverilog -g2012 -s tb_ov5640_dual_init_sync -o "$d/ov.vvp" $t "$u/rtl/i2c_master.v" "$u/rtl/ov5640_init_rom_v4.v" "$u/rtl/ov5640_dual_init_sync.v"
 if($LASTEXITCODE){throw 'OV compilation'}
 vvp "$d/ov.vvp"
}
iverilog -g2001 -s tb_shortrow -o "$d/remap.vvp" verification/v5_audit/tb_shortrow.v hardware/fpga_core/remap_bilinear.v
if($LASTEXITCODE){throw 'remap compilation'}
vvp "$d/remap.vvp"
Write-Output 'Only widen pick counter in temporary copy (not the active RTL)'
(Get-Content -Raw -Encoding utf8 hardware/fpga_core/ccl_3d_locator.v) -replace 'reg \[7:0\]  pick_k;', 'reg [8:0]  pick_k;' |Set-Content -Encoding ascii "$d/wide.v"
iverilog -g2001 -s tb_ccl_limits -o "$d/fix.vvp" verification/v5_audit/tb_ccl_limits.v "$d/wide.v"
if($LASTEXITCODE){throw 'patch compilation'}
vvp "$d/fix.vvp"
