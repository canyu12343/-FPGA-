# Build only. No access to the board. Recreate both camera overlays from tracked files.
[CmdletBinding()]
param([switch]$StageOnly,
      [string]$Pds='D:/PDS_2025.2/PDS_2025.2-ads/bin/pds_shell.exe',
      [string]$IcarusPath='D:/cerc01/oss-cad-suite/bin/iverilog.exe')
$ErrorActionPreference='Stop'
$root=(Resolve-Path -LiteralPath "$PSScriptRoot/../../..").Path
$dir=Join-Path $root ('.sim_out/v11/hdmi_live_'+(Get-Date -Format yyyyMMdd_HHmmss_ffffff))
$src=Join-Path $dir 'src'
$ref=@{
    'i2c_master.v'='F79BFB80F64027131EA8C7A0C4B735AD86A64C8396882CA16CF24CCF5EC63306'
    'ov5640_dual_init_sync.v'='8DFF87CBF80B137540F7AD15438A8B587D830A3344E2DD18F11936B23B205484'
}
New-Item -ItemType Directory -Path $src | Out-Null
python -s -B -X utf8 "$PSScriptRoot/camera_sources.py" $src
if($LASTEXITCODE){throw 'camera overlay failed'}
foreach($name in $ref.Keys){
    if((Get-FileHash -LiteralPath "$src/$name").Hash -ne $ref[$name]){throw "reference changed: $name"}
}
foreach($name in 'hdmi_live_v15.v','live_eye_v15.v','live_report.v','live_scan.v','build.tcl',
        '../hdmi_probe_v11/probe_bus.v','../io_v8/ms7210_rom_v8.v',
        '../live_uart_dual/rtl/uart_tx_8n2.v','../live_uart_dual/rtl/ov5640_init_rom_v4.v'){
    Copy-Item -LiteralPath "$PSScriptRoot/$name" -Destination $src
}
$fdc=Get-Content -LiteralPath "$PSScriptRoot/../io_v8/io_v8.fdc"
$pads=@($fdc | Where-Object {
    $_ -cmatch '^define_attribute \{p:(clk|rstn|uart_rx|uart_tx|cam[12]_(?:reset|data\[[0-7]\]|pclk|href|vsync)|i2c_s[dc][al]\[[12]\]|hd_scl|hd_sda|rstn_out|pix_clk|de_out|hs_out|vs_out|[rgb]_out\[[0-7]\])\} '
} | ForEach-Object {
    if($_ -cmatch '^define_attribute \{p:([rgb]_out\[[0-7]\]|de_out|hs_out)\} \{PAP_IO_SLEW\} '){
        $_.Replace('{FAST}','{SLOW}')
    }else{$_}
})
$pins=@($pads | Where-Object {$_ -match 'PAP_IO_LOC'} | ForEach-Object {($_ -split ' ')[-1]})
if ($pins.Count -ne 63 -or ($pins | Sort-Object -Unique).Count -ne 63) {throw 'incorrect pin set'}
if(@($pads|Where-Object {$_ -match '([rgb]_out\[.\]|de_out|hs_out)\} \{PAP_IO_SLEW\} \{SLOW\}'}).Count -ne 26){throw 'slew count'}
@(
    'create_clock -name {clk_27m} [get_ports {clk}] -period {37.037} -waveform {0.000 18.519}'
    'create_clock -name {cam1_pclk} [get_ports {cam1_pclk}] -period {17.857}'
    'create_clock -name {cam2_pclk} [get_ports {cam2_pclk}] -period {17.857}'
    'create_generated_clock -name {pixel} -source [get_ports {clk}] -multiply_by 11 -divide_by 4 [get_pins {video/CLKOUT0}]'
    'set_clock_groups -asynchronous -group [get_clocks {clk_27m}] -group [get_clocks {pixel}] -group [get_clocks {cam1_pclk}] -group [get_clocks {cam2_pclk}]'
    'set_false_path -from [get_ports {rstn}]'
    'set_false_path -from [get_ports {uart_rx}]'
    'set_false_path -from [get_ports {i2c_sda[*]}]'
    $pads
) | Set-Content -LiteralPath "$src/probe.fdc" -Encoding ascii
$files=@(Get-ChildItem -LiteralPath $src -Filter '*.v' | ForEach-Object {$_.FullName})
$prevPath=$env:PATH
$toolsDir=Split-Path -Parent $IcarusPath
try {
    $env:PATH="$toolsDir;$toolsDir/../lib;$prevPath"
    & $IcarusPath -g2012 -s hdmi_live_v15 -i -tnull @files
} finally {$env:PATH=$prevPath}
if($LASTEXITCODE -ne 0){throw 'syntax failure'}
Get-ChildItem -LiteralPath $src -File | Get-FileHash | Export-Csv -LiteralPath "$dir/hashes.csv"
if($StageOnly){Write-Output "STAGED $dir";return}
if(Get-Process -Name pds_shell -ErrorAction SilentlyContinue){throw 'another build still active'}
Write-Output "START $dir"
Push-Location -LiteralPath $dir
try {
    & $Pds -file "$src/build.tcl" *> "$dir/build.log"
    $code=$LASTEXITCODE
    $task="$dir/prj_tasks/pnr_1"
    $path="$task/generate_bitstream/hdmi_live_v15.sbit"
    $timing="$task/report_timing/hdmi_live_v15.rtr"
    $ok=($code -eq 0 -and (Test-Path -LiteralPath $path) -and (Test-Path -LiteralPath $timing) -and
        !(Select-String -Quiet '^E:|DRC-20(18|64)|Adm-40(88|96)' -LiteralPath "$dir/build.log") -and
        (Select-String -Quiet 'HDMI_LIVE_COMPLETE' -LiteralPath "$dir/build.log") -and
        (Select-String -Quiet 'Design Summary .*All Constraints Met' -LiteralPath $timing) -and
        (Select-String -Quiet 'pixel' -LiteralPath $timing))
    "Internal timing only, passed=$ok return=$code" | Tee-Object -FilePath "$dir/status.txt"
    if (!$ok) {throw "PDS diagnostic build failed, inspect $dir"}
    Get-FileHash -LiteralPath $path | Format-List Path,Hash
} finally {
    Pop-Location
}
