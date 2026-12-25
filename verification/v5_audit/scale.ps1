$ErrorActionPreference='Stop'
Set-Location (Join-Path $PSScriptRoot "../..")
$d=New-Item -ItemType Directory -Force .sim_out/v5_audit/scale720
$top=Get-Content hardware/pds_championship/championship_synth_wrap.v -Raw -Encoding utf8
$top=$top.Replace('IMG_W = 640','IMG_W = 1280').Replace('IMG_H = 480','IMG_H = 720').Replace('DMAX  = 64','DMAX  = 96')
$top=$top.Replace('.BUF_ROWS(64),','.BUF_ROWS(64), .FX_INT(1172), .FY_INT(1172), .CX_INT(640), .CY_INT(360), .FB_MM_Q4(562560),')
$top=$top.Replace("16'd245","16'd490").Replace("16'd391","16'd782").Replace("16'd80","16'd160").Replace("16'd1024","16'd1520")
$top |Set-Content -Encoding ascii "$d/scale.v"
$script=Get-Content .sim_out/pds_v4_verify/verify_v4.tcl|Where-Object {$_ -notmatch "^(dev_map|place|route|report)"}
$script=$script -replace 'stereo_v4.pds','v5scale.pds' -replace 'D:/FPGA/hardware/pds_championship/championship_synth_wrap.v','D:/FPGA/.sim_out/v5_audit/scale720/scale.v'
$script+'exit'|Set-Content -Encoding ascii "$d/scale.tcl"
Set-Location $d
& "D:\PDS_2025.2\PDS_2025.2-ads\bin\pds_shell.exe" -file scale.tcl *> stdout.log
Get-Content stdout.log -Tail 6
