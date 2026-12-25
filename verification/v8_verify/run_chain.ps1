$ErrorActionPreference="Stop"
Set-Location "$PSScriptRoot/../.."
$env:PATH="D:/cerc01/oss-cad-suite/bin;D:/cerc01/oss-cad-suite/lib;"+$env:PATH
$d="$PWD/.sim_out/v8/chain_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -ItemType Directory $d | Out-Null
$src=Get-Content hardware/pds_board_vga64/io_v8/sources.txt | Where-Object {$_ -notlike '*/io_clocks_v8.v'}
Get-FileHash -Path $src | Export-Csv "$d/hashes.csv"
iverilog -g2012 -s tb_io_chain_v8 -o "$d/run.vvp" verification/v8_verify/tb_io_chain_v8.sv @src
if($LASTEXITCODE){throw "compile failed"}
Set-Location $d
vvp run.vvp | Tee-Object chain.log
if($LASTEXITCODE){throw "sim failed"}
python -s -B "$PSScriptRoot/check_chain.py" chain.bin | Tee-Object pixels.log
if($LASTEXITCODE){throw "pixels failed"}
