param([Parameter(Mandatory)][ValidatePattern('^(?:scene|light|bus|preview|resync)_\d{8}_\d{6}_\d{6}_s[123]$')][string]$Run)
# Single isolated implementation. No programmer, real camera or network side effects.
$ErrorActionPreference='Stop'
$homeDir=(Resolve-Path -LiteralPath "$PSScriptRoot/../..").Path
$out=Join-Path $homeDir ".sim_out/pds_v10/$Run"
Set-Location -LiteralPath $homeDir
$kind=$Run.Split('_')[0]
$version=@{scene=93;light=94;bus=95;preview=96;resync=97}[$kind]
$cfg=Get-Content -LiteralPath "$out/$kind.json" -Raw|ConvertFrom-Json
if($cfg.run_type -ne "staged_$kind" -or $cfg.name -ne $Run -or $cfg.epoch -ne $version -or !$cfg.cell){throw 'Physical cell stage required'}
if((Test-Path -LiteralPath "$out/status.log") -or (Test-Path -LiteralPath "$out/build.log") -or (Test-Path -LiteralPath "$out/prj_tasks")){throw 'Already started'}
if(Get-Process pds_shell -ErrorAction SilentlyContinue){throw 'Other PDS job in progress'}
if((Get-PSDrive D).Free -lt 10GB){throw 'Check free space'}
python -s -B -X utf8 "$homeDir/verification/v11_verify/${kind}_stage.py" --check $Run
if($LASTEXITCODE){throw 'Source verification failed'}
$env:GBE_V9_SEED=$Run.Substring($Run.Length-1)
$tool='D:/PDS_2025.2/PDS_2025.2-ads/bin/pds_shell.exe'
Set-Location -LiteralPath $out
"$(Get-Date -Format o) START $Run" | Tee-Object status.log
& $tool -file "$out/src/build.tcl" *> build.log
if($LASTEXITCODE -or !(Select-String -Pattern '^GBE_V9_COMPLETE' -Quiet -LiteralPath build.log)){
    "$(Get-Date -Format o) FAILED $Run" | Tee-Object status.log -Append
    throw 'PDS failed'
}
"$(Get-Date -Format o) DONE $Run" | Tee-Object status.log -Append
