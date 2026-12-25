# OSC9 and D603 local bench. No Flash operation and no changes to network settings.
param([ValidateSet('Check','Package','Load','Sync','Status','Live','Record','Audit')][string]$Mode='Check',
      [ValidatePattern('^(sync|live|gbe)_pds_\d{8}_\d{6}_\d{3}$')][string]$Project,
      [ValidatePattern('^live_sim_\d{8}_\d{6}_\d{3}$')][string]$Functional,
      [ValidateRange(12,3600)][int]$Seconds=30,
      [ValidatePattern('^COM[1-9]\d{0,2}$')][string]$Port='COM9',
      [string]$CaptureAudit,[string]$Session,[switch]$IsolatedCable,[switch]$Witness,
      [switch]$Cloud,[switch]$Continuous,[switch]$HelpOnly)
$ErrorActionPreference='Stop'
Set-Location "$PSScriptRoot/../.."
$root=$PWD.Path
if($HelpOnly){
    Write-Output 'Check / Package / Load / Sync / Status / Live / Record use -Project <sync_pds_..., gbe_pds_... or live_pds_...>.'
    Write-Output 'Status only listens for OSC9 A5 39 reports. Use 12..120 seconds. It does not verify video or timing.'
    Write-Output 'For OSC9 add -Functional live_sim_... and optionally -CaptureAudit for the real profile.'
    Write-Output 'Only Load invokes the SRAM programmer. Use Audit -Session <dir> for a receipt check.'
    exit 0
}
if($Mode -eq 'Audit'){
    if(!$Session){throw 'Specify one complete station session directory.'}
    & python -X utf8 -B -s software/host_pc/contest_audit_v9.py $Session
    exit $LASTEXITCODE
}
if(!$Project){throw 'Select the exact project from the release notes or manifest.'}
if(($Mode -eq 'Load') -and !$IsolatedCable){throw 'Connect the board only to an isolated test port, then use -IsolatedCable.'}
$checks=@('verification/v9_verify/station_release.py',$Project)
if($Functional){$checks+=@('--bench',$Functional)}
if($CaptureAudit){$checks+=@('--audit',$CaptureAudit)}
if($Mode -eq 'Package'){$checks+='--package'}
$line=& python -X utf8 -B -s @checks
if($LASTEXITCODE){throw 'Source, routing, simulation or calibration verification failed.'}
$info=($line -join '') | ConvertFrom-Json
$bit=(Resolve-Path -LiteralPath (Join-Path $root $info.bit)).Path
if(!$info.internal_pass -or !$bit.EndsWith('.sbit') -or (Get-FileHash -LiteralPath $bit -Algorithm SHA256).Hash -ne $info.sha256){
    throw 'Cannot verify the exact SRAM image'
}
if($Mode -in 'Check','Package'){
    $info | ConvertTo-Json -Depth 5
    if($Mode -eq 'Check' -and $info.mode -ne 'D603'){
        & python -s -B -X utf8 -c "import sys;sys.path.insert(0,'software/host_pc');from contest_native_v9 import library;library();print('OSC9 software receiver verified')"
        if($LASTEXITCODE){throw 'Build the local Win64 receiver first'}
    }
    exit 0
}
if($Mode -eq 'Load'){
    $bench=Join-Path $root ("verification/board_test_kit/results_v9/load_"+(Get-Date -Format yyyyMMdd_HHmmss_fff))
    New-Item -ItemType Directory $bench -ErrorAction Stop|Out-Null
    $cfg='D:/PDS_2025.2/PDS_2025.2-ads/bin/cdt_cfg_shell.exe'
    $info | ConvertTo-Json -Depth 5 | Set-Content -LiteralPath "$bench/verified.json" -Encoding utf8
    Set-Location -LiteralPath $bench
    function Invoke-Osc9Chain([string]$step,[string[]]$commands){
        $tcl=("$bench/$step.tcl").Replace('\','/')
        $commands | Set-Content -LiteralPath $tcl -Encoding ascii
        & $cfg -ip 127.0.0.1 -port 65510 -file $tcl *> "$step.log"
        $rc=$LASTEXITCODE
        $out=Get-Content -LiteralPath "$step.log" -Raw
        if($rc -ne 0 -or $out -match '(?m)^E:' -or $out -notmatch 'cfg_scan_chain successfully' -or
           [regex]::Matches($out,'(?m)^Cable index ').Count -ne 1 -or
           [regex]::Matches($out,'(?m)^PG2L200H\s*$').Count -ne 1 -or
           [regex]::Matches($out,'This device configure situation').Count -ne 1){throw "Expected one PG2L200H. See $bench/$step.log"}
        if($step -eq 'load' -and ($out -notmatch 'cfg_program successfully' -or $out -notmatch 'The done bit is 1')){
            throw 'SRAM DONE not confirmed'
        }
    }
    Invoke-Osc9Chain 'scan' @('cfg_scan_chain','exit')
    if((Get-FileHash -LiteralPath $bit -Algorithm SHA256).Hash -ne $info.sha256){throw 'Image changed'}
    $file=$bit.Replace('\','/')
    Invoke-Osc9Chain 'load' @('cfg_scan_chain',"cfg_assign_file -file {$file}",'cfg_program','exit')
    Write-Output "SRAM $($info.mode) DONE=1. Evidence $bench"
    exit 0
}
if($Mode -eq 'Sync'){
    if($info.mode -ne 'D603'){throw 'Use the D603 image for the synchronization probe.'}
    $out=Join-Path $root ("verification/board_test_kit/results_v9/com_"+(Get-Date -Format yyyyMMdd_HHmmss_fff))
    & python -X utf8 -s -B software/host_pc/com9_verify_v9.py --port $Port --seconds $Seconds --out $out
    exit $LASTEXITCODE
}
if($info.mode -notin @('OSC9_identity','OSC9_physical')){throw 'Video requires the OSC9 image.'}
if($Mode -eq 'Status'){
    if($Seconds -gt 120 -or $Witness -or $Cloud -or $Continuous){throw 'Status accepts only passive monitoring for 12..120 seconds.'}
    $out=Join-Path $root ("verification/board_test_kit/results_v9/status_"+(Get-Date -Format yyyyMMdd_HHmmss_fff))
    & python -X utf8 -s -B software/host_pc/status_osc9_v9.py --port $Port --seconds $Seconds --out $out
    $rc=$LASTEXITCODE
    if(Test-Path -LiteralPath "$out/summary.json"){
        $info | ConvertTo-Json -Depth 5 | Set-Content -LiteralPath "$out/firmware_expected.json" -Encoding utf8
        Write-Output $out
    }
    exit $rc
}
if(($Witness -or $Cloud -or $Continuous) -and $info.mode -ne 'OSC9_physical'){
    throw 'XYZ, metrology and its timestamp witness require an audited optical profile.'
}
$opts=@('software/host_pc/contest_station_v9.py','--buffered')
if($Mode -eq 'Record'){
    if($Cloud){throw 'Use Live for the second window.'}
    $opts+=@('--headless','--seconds',$Seconds)
}
if($info.mode -eq 'OSC9_physical'){
    $opts+=@('--profile',$info.optical_profile,'--calibration',$info.calibration,'--audit',$info.audit)
    if($Witness){$opts+=@('--latency-port',$Port)}
    if($Cloud){$opts+='--cloud'}
    if($Continuous){$opts+='--continuous'}
}
$sessionPath=Join-Path $root ("verification/board_test_kit/results_v9/station/OSC9_"+(Get-Date -Format yyyyMMdd_HHmmss_fff))
$opts+=@('--out',$sessionPath)
& python -X utf8 -B -s @opts
$result=$LASTEXITCODE
if(Test-Path -LiteralPath "$sessionPath/summary.json"){
    $info | ConvertTo-Json -Depth 5 | Set-Content -LiteralPath "$sessionPath/firmware_expected.json" -Encoding utf8
    & python -X utf8 -B -s software/host_pc/contest_audit_v9.py $sessionPath
    if($Mode -eq 'Record' -and $LASTEXITCODE -ne 0){exit $LASTEXITCODE}
}
exit $result
