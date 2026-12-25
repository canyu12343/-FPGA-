$ErrorActionPreference = "Stop"
Set-Location (Join-Path $PSScriptRoot "../..")
& ./verification/arch_review/run_rtl.ps1
$env:PATH="D:\cerc01\oss-cad-suite\bin;D:\cerc01\oss-cad-suite\lib;"+$env:PATH
$d=New-Item -ItemType Directory -Force .sim_out/v5_audit
$env:TEMP=$env:TMP=$env:TMPDIR=$d.FullName
$rtl=Get-Content .sim_out/pds_v4_verify/verify_v4.tcl | ForEach-Object {if($_ -match '^add_design \{(.+)\}'){ $Matches[1] }}
$u='hardware/pds_board_vga64/live_uart_dual'
foreach($tb in 'hardware/fpga_core/tb_sgm_5path_wta_fused.v','hardware/fpga_sys/tb_frame_admit_v4.v','hardware/fpga_sys/tb_stereo_vision_top.v',"$u/sim/tb_ov5640_dual_init_sync.v"){
 $top=[IO.Path]::GetFileNameWithoutExtension($tb)
 Write-Output "Testing $top"
 $gen=if($top -like "tb_ov*"){"-g2012"}else{"-g2001"}
 iverilog $gen -s $top -o "$d/$top.vvp" $tb $rtl "$u/rtl/i2c_master.v" "$u/rtl/ov5640_init_rom_v4.v" "$u/rtl/ov5640_dual_init_sync.v"
 if($LASTEXITCODE){throw "compile failed"}
 vvp "$d/$top.vvp"
 if($LASTEXITCODE){throw "vvp failed"}
}

