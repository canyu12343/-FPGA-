$ErrorActionPreference='Stop'
Set-Location "$PSScriptRoot/../.."
$env:PATH="D:/cerc01/oss-cad-suite/bin;D:/cerc01/oss-cad-suite/lib;"+$env:PATH
$io="$PWD/hardware/pds_board_vga64/io_v8"
$src=Get-Content "$io/sources.txt"
$d="$PWD/.sim_out/v8/verify_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -Type Directory $d | Out-Null
$lib='D:/PDS_2025.2/PDS_2025.2-ads/arch/vendor/pango/logos2/common/lib/gtp_lib.v'
Get-FileHash -Path $src | Export-Csv "$d/source_hashes.csv"
iverilog -g2012 -tnull -s io_v8 $lib @src
if($LASTEXITCODE){throw 'Top elaboration failed'}
Set-Location $d
foreach($t in 'control','capture','video','mac','feedback'){
    $rtl=(Get-ChildItem "$io/*.v").FullName
    if($t -eq 'feedback'){$rtl=@("$PSScriptRoot/../../hardware/fpga_core/sgm_feedback_v6.v")}
    iverilog -g2012 -s "tb_${t}_v8" -o "$t.vvp" "$PSScriptRoot/tb_${t}_v8.sv" @rtl
    if($LASTEXITCODE){throw "Compile $t failed"}
    vvp "$t.vvp" | Tee-Object "$t.log"
    if($LASTEXITCODE -or !(Select-String '^PASS' "$t.log" -Quiet)){throw "$t failed"}
}
python -s -B "$PSScriptRoot/check_wire.py" mac.bin | Tee-Object wire.log
if($LASTEXITCODE){throw 'MAC wire audit failed'}
"PASS $(Get-Date -Format o)" | Set-Content status.txt
