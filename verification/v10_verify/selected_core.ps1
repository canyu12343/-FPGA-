# No PDS, programming or serial access. -StageOnly reconstructs versioned inputs.
param([switch]$StageOnly)
$ErrorActionPreference='Stop'
if ($StageOnly) {
    $out=& "$PSScriptRoot/run_pds.ps1" -Design octet -Seeds 1,2,3 -PeriodPs 9000 -StageOnly
    if($LASTEXITCODE -ne 0){throw 'Isolated stage failed'}
    $name=Split-Path -Leaf (@($out)[-1])
    & python -s -B -X utf8 "$PSScriptRoot/qualified_core.py" $name
} else {
    & python -s -B -X utf8 "$PSScriptRoot/qualified_core.py"
}
if($LASTEXITCODE -ne 0){throw 'Core checks failed'}
