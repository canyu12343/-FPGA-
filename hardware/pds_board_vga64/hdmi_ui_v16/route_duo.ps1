# Offline only. No cable access. Keeps the prior working build untouched.
[CmdletBinding()]
param([Parameter(Mandatory)][ValidatePattern('^hdmi_pair_\d{8}_\d{6}_\d{6}$')][string]$Run)
$ErrorActionPreference='Stop'
$root=(Resolve-Path -LiteralPath "$PSScriptRoot/../../..").Path
$d=Join-Path $root ".sim_out/v11/$Run"
if(Get-Process -Name pds_shell -ErrorAction SilentlyContinue){throw 'Another PDS build active'}
foreach($name in 'status.log','build.log','prj_tasks'){
    if(Test-Path -LiteralPath "$d/$name"){throw 'Use a new run ID'}
}
$bin=if($env:PG200_PDS){$env:PG200_PDS}else{'D:/PDS_2025.2/PDS_2025.2-ads/bin'}
if(!(Test-Path -LiteralPath "$bin/pds_shell.exe")){throw 'Set PG200_PDS to the PDS binary directory'}
if(([IO.DriveInfo]::new([IO.Path]::GetPathRoot($root))).AvailableFreeSpace -lt 5GB){throw 'Check storage'}
python -s -B -X utf8 "$PSScriptRoot/duo_build.py" checked $Run
if($LASTEXITCODE){throw 'Missing source or simulation proof'}
Push-Location -LiteralPath $d
try {
    "$(Get-Date -Format o) START $Run" | Tee-Object -FilePath status.log
    & "$bin/pds_shell.exe" -file "$d/src/build.tcl" *> build.log
    if($LASTEXITCODE){throw 'PDS route failed'}
    $row=python -s -B -X utf8 "$PSScriptRoot/duo_build.py" audit $Run
    if($LASTEXITCODE){throw 'Pin, bitstream or timing error'}
    $row|Set-Content -LiteralPath verified.json -Encoding utf8
    $data=$row | ConvertFrom-Json
    $data.clocks|ConvertTo-Json
    "$(Get-Date -Format o) DONE $Run SHA256 $($data.bit_sha256)" | Tee-Object -FilePath status.log -Append
} finally {
    Pop-Location
}
