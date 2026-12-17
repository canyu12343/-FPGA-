Set-Location (Join-Path $PSScriptRoot "../..")
$env:PATH="D:\cerc01\oss-cad-suite\bin;D:\cerc01\oss-cad-suite\lib;"+$env:PATH
$d=New-Item -ItemType Directory -Force .sim_out/v5_audit
$env:TEMP=$env:TMP=$env:TMPDIR=$d.FullName
$all=Get-ChildItem fpga_core,fpga_sys,pds_board_vga64,pds_championship -File -Recurse -Filter '*.v'|Where-Object {$_.Name -notmatch '^tb_' -and $_.FullName -notmatch '\\sim\\'}
"Files: "+$all.Count
iverilog -g2001 -Wall -tnull $all.FullName
"Exit: "+$LASTEXITCODE
if($LASTEXITCODE){throw 'lint failed'}
