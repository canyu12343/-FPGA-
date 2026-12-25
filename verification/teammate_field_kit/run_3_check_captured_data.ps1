param([switch]$HelpOnly)
$ErrorActionPreference='Stop'
Write-Host '默认仅审计标定、开发与空桌数据，盲测保持封存。' -ForegroundColor Cyan
$opts=@('-s','-B','-X','utf8','-u',(Join-Path $PSScriptRoot 'verify_dataset_integrity.py'),'--dev-only')
if ($HelpOnly){$opts+='--help'}
& python @opts
exit $LASTEXITCODE
