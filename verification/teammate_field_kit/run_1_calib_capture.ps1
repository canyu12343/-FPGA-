param(
    [ValidateSet("osv8","serial","dir")]
    [string]$Mode = "serial",
    [string]$Port = "COM9",
    [string]$WatchDir = "$PSScriptRoot\live_watch",
    [double]$SquareMm = 0,
    [switch]$SwapLR,
    [switch]$HelpOnly
)

Write-Host "=====================================================" -ForegroundColor Cyan
Write-Host "  OmniStereo-PG200 队友一键标定采集工具 (9x6棋盘格)" -ForegroundColor Cyan
Write-Host "=====================================================" -ForegroundColor Cyan

$ErrorActionPreference="Stop"
$entry=Join-Path $PSScriptRoot "teammate_calib_capture.py"
$opts=@('-s','-B','-X','utf8','-u',$entry,'--mode',$Mode,'--port',$Port)
if ($Mode -eq 'dir') {$opts+=@('--watch-dir',$WatchDir)}
if ($SwapLR){$opts+='--swap-lr'}
if ($SquareMm -lt 0){throw 'SquareMm must be positive'}
if ($SquareMm -gt 0) {$opts+=@('--square-mm',$SquareMm.ToString([Globalization.CultureInfo]::InvariantCulture))}
if ($HelpOnly){$opts+='--help'}
& python @opts
exit $LASTEXITCODE
