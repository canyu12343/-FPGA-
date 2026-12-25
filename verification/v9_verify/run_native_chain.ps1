$ErrorActionPreference='Stop'
Set-Location "$PSScriptRoot/../.."
$env:PATH="D:/cerc01/oss-cad-suite/bin;D:/cerc01/oss-cad-suite/lib;"+$env:PATH
$d="$PWD/.sim_out/v9/chain_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -ItemType Directory "$d/src" | Out-Null
Write-Output $d
$src=Get-Content hardware/pds_board_vga64/io_v9/sources.txt | Where-Object {$_ -notlike '*/io_clocks_v8.v'}
$src+=@("verification/v9_verify/tb_io_chain_v9.sv")
foreach($f in $src){Copy-Item -LiteralPath $f -Destination "$d/src"}
Get-FileHash -Path ($src+@("verification/v8_verify/check_chain.py","software/host_pc/udp_cam_v8.py")) | Export-Csv "$d/hashes.csv"
$files=(Get-ChildItem "$d/src" -File).FullName
iverilog -g2012 -s tb_io_chain_v9 -o "$d/run.vvp" @files
if($LASTEXITCODE){throw "compile failed"}
Set-Location $d
vvp run.vvp | Tee-Object chain.log
if($LASTEXITCODE){throw "sim failed"}
python -s -B "$PSScriptRoot/../v8_verify/check_chain.py" chain.bin | Tee-Object pixels.log
if($LASTEXITCODE){throw "pixels failed"}
"PASS" | Set-Content status.txt
