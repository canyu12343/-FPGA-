# Offline only. The build script has no device programming step.
[CmdletBinding()]
param([ValidateSet(720,1080)][int]$Lines=720,
      [string]$Pds='D:/PDS_2025.2/PDS_2025.2-ads/bin/pds_shell.exe')
$ErrorActionPreference='Stop'
$root=(Resolve-Path -LiteralPath "$PSScriptRoot/../../..").Path
$dir=Join-Path $root ('.sim_out/v11/hdmi_{0}_{1}' -f $Lines,(Get-Date -Format yyyyMMdd_HHmmss_ffffff))
$src=Join-Path $dir 'src'
New-Item -ItemType Directory -Path $src | Out-Null
foreach ($name in 'probe_pattern.v','probe_bus.v','build.tcl','../io_v8/ms7210_rom_v8.v','../live_uart_dual/rtl/uart_tx_8n2.v') {
    Copy-Item -LiteralPath "$PSScriptRoot/$name" -Destination $src
}
$rtl=Get-Content -LiteralPath "$PSScriptRoot/hdmi_probe_v11.v" -Raw
if ([regex]::Matches($rtl,'localparam integer FULL=0;').Count -ne 1) {throw 'ambiguous build mode'}
if ($Lines -eq 1080) {$rtl=$rtl.Replace('localparam integer FULL=0;', 'localparam integer FULL=1;')}
Set-Content -LiteralPath "$src/hdmi_probe_v11.v" -Value $rtl -Encoding ascii

# Inherit only the selected pads and their electrical settings from the board.
$fdc=Get-Content -LiteralPath "$PSScriptRoot/../io_v8/io_v8.fdc"
$pads=@($fdc | Where-Object {
    $_ -cmatch '^define_attribute \{p:(clk|rstn|uart_tx|cam[12]_reset|hd_scl|hd_sda|rstn_out|pix_clk|de_out|hs_out|vs_out|[rgb]_out\[[0-7]\])\} '
})
$pins=@($pads | Where-Object {$_ -match 'PAP_IO_LOC'} | ForEach-Object {($_ -split ' ')[-1]})
if ($pins.Count -ne 36 -or ($pins | Sort-Object -Unique).Count -ne 36) {throw 'incorrect pin set'}
$ratio=if ($Lines -eq 1080) {2} else {4}
@(
    'create_clock -name {clk_27m} [get_ports {clk}] -period {37.037} -waveform {0.000 18.519}'
    ('create_generated_clock -name {pixel} -source [get_ports {clk}] -multiply_by 11 -divide_by '+$ratio+' [get_pins {video/CLKOUT0}]')
    'set_false_path -from [get_ports {rstn}]'
    $pads
) | Set-Content -LiteralPath "$src/probe.fdc" -Encoding ascii
Get-ChildItem -LiteralPath $src -File | Get-FileHash | Export-Csv -LiteralPath "$dir/hashes.csv"
Write-Output "START $dir"
Push-Location -LiteralPath $dir
try {
    & $Pds -file "$src/build.tcl" *> "$dir/build.log"
    $code=$LASTEXITCODE
    $task="$dir/prj_tasks/pnr_1"
    $path="$task/generate_bitstream/hdmi_probe_v11.sbit"
    $timing="$task/report_timing/hdmi_probe_v11.rtr"
    $ok=($code -eq 0 -and (Test-Path -LiteralPath $path) -and (Test-Path -LiteralPath $timing) -and
        !(Select-String -Quiet '^E:|DRC-20(18|64)|Adm-40(88|96)' -LiteralPath "$dir/build.log") -and
        (Select-String -Quiet 'HDMI_PROBE_COMPLETE' -LiteralPath "$dir/build.log") -and
        (Select-String -Quiet 'Design Summary .*All Constraints Met' -LiteralPath $timing) -and
        (Select-String -Quiet 'pixel' -LiteralPath $timing))
    "Internal timing only, passed=$ok lines=$Lines return=$code" | Tee-Object -FilePath "$dir/status.txt"
    if (!$ok) {throw "PDS diagnostic build failed, inspect $dir"}
    $audit=& python -s -B -X utf8 "$PSScriptRoot/audit_probe.py" $dir
    if ($LASTEXITCODE -ne 0) {throw "Pin/timing audit failed in $dir"}
    $audit | Set-Content -LiteralPath "$dir/pin_check.json" -Encoding ascii
    Get-FileHash -LiteralPath $path | Format-List Path,Hash
} finally {
    Pop-Location
}
