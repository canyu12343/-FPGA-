param(
    [ValidateSet("osv8","serial","dir")]
    [string]$Mode = "serial",
    [string]$Port = "COM9",
    [string]$WatchDir = "$PSScriptRoot\live_watch",
    [switch]$SwapLR,
    [switch]$HelpOnly
)

Write-Host "=====================================================" -ForegroundColor Cyan
Write-Host "  OmniStereo-PG200 队友一键实物/空桌 8帧采集工具" -ForegroundColor Cyan
Write-Host "=====================================================" -ForegroundColor Cyan

$ErrorActionPreference="Stop"
$entry=Join-Path $PSScriptRoot "teammate_box_capture.py"
$opts=@('-s','-B','-X','utf8','-u',$entry,'--mode',$Mode,'--port',$Port)
if ($Mode -eq 'dir') {$opts+=@('--watch-dir',$WatchDir)}
if ($SwapLR){$opts+='--swap-lr'}
if ($HelpOnly){$opts+='--help'}
& python @opts
exit $LASTEXITCODE
