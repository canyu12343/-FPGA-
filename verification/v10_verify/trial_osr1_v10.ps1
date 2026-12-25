# Explicit, one-shot, volatile comparison. No Flash, network configuration or COM writes.
# This script needs the two verified display helpers running and idle.
param([Parameter(Mandatory)][ValidatePattern('^camera_\d{8}_\d{6}_\d{6}_s[123]$')][string]$Run,
      [Parameter(Mandatory)][int]$Interface,[Parameter(Mandatory)][string]$LocalAddress,
      [ValidateRange(20,180)][int]$Seconds=60,
      [switch]$IsolatedCable,[switch]$Program)
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot/../..").Path
Set-Location -LiteralPath $root
$marker="$root/.sim_out/v10/portal.pause"
$profile="$root/.sim_out/v10/active_grid_v10.json"
$activeHash=(Get-FileHash -LiteralPath $profile).Hash
$p=(Get-Content -LiteralPath $profile -Raw | ConvertFrom-Json)
$prior=$p.image
if($p.epoch -ne 89 -or $p.metric -or $p.image_mode -ne 'component_diagnostic' -or $prior -notmatch '^camera_\d{8}_\d{6}_\d{6}_s[123]$'){throw 'Incorrect source'}
function Confirm-IdleReceivers {
    $cam=Invoke-RestMethod -Uri 'http://127.0.0.1:18611/health' -TimeoutSec 3 -NoProxy
    $view=Invoke-RestMethod -Uri 'http://127.0.0.1:18612/health' -TimeoutSec 3 -NoProxy
    if($cam.udp -ne $false -or $cam.state -notin @('idle','paused') -or $null -ne $cam.last -or
       $view.state -ne 'waiting' -or $view.metric -ne $false -or
       (Get-NetUDPEndpoint -LocalPort 52010 -ErrorAction SilentlyContinue)){throw 'Display or receiver still active'}
    if((Get-FileHash -LiteralPath $profile).Hash -ne $activeHash){throw 'Profile changed'}
    if(!(Get-CimInstance Win32_SerialPort -Filter "DeviceID='COM9'" | Where-Object {$_.PNPDeviceID -match '^USB\\VID_10C4&PID_EA60\\'})){throw 'COM9 not present'}
}
if(Test-Path -LiteralPath $marker){throw 'Another test owns portal.pause'}
Confirm-IdleReceivers
python -s -B -X utf8 "$PSScriptRoot/active_receiver_v10.py" --check
if($LASTEXITCODE){throw 'Bad live manifest'}
pwsh.exe -NoProfile -NonInteractive -File "$PSScriptRoot/load_osr1_v10.ps1" -Run $Run -Interface $Interface -LocalAddress $LocalAddress
if($LASTEXITCODE){throw 'Candidate or rollback preflight failed'}
$undo=pwsh.exe -NoProfile -NonInteractive -File "$PSScriptRoot/load_paced_v10.ps1" -Run $prior -Interface $Interface -LocalAddress $LocalAddress
if($LASTEXITCODE -or ($undo|ConvertFrom-Json).sha -ne $p.sha){throw 'Prior preflight failed'}
if(!$Program){"PASS OSR1 reversible preflight, not programmed";exit 0}
if(!$IsolatedCable){throw 'Isolated link required'}
if((Get-Process pds_shell -ErrorAction SilentlyContinue)){throw 'Wait for place and route'}
$token="trial $Run $PID"
$archive="$root/board_test_kit/results_v10"
$d="$archive/compare_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -ItemType Directory -Path $d | Out-Null
Write-Output $d
function Write-LinkStats([string]$stage) {
    $a=Get-NetAdapter -InterfaceIndex $Interface
    $t=Get-NetAdapterStatistics -Name $a.Name
    [PSCustomObject]@{time=(Get-Date -Format o);index=$Interface;speed=$a.LinkSpeed;
       rx=$t.ReceivedUnicastPackets;bytes=$t.ReceivedBytes;drops=$t.ReceivedDiscardedPackets;
       errs=$t.ReceivedPacketErrors}|ConvertTo-Json|Set-Content -LiteralPath "$d/$stage.json"
}
function Invoke-VolatileLoad([string]$loader,[string]$image,[string]$label) {
    $lines=pwsh.exe -NoProfile -NonInteractive -File "$PSScriptRoot/$loader.ps1" -Run $image -Interface $Interface -LocalAddress $LocalAddress -Program -IsolatedCable | Tee-Object -FilePath "$d/$label.log"
    $rc=$LASTEXITCODE
    $msg=$lines -join [Environment]::NewLine
    Write-Host $msg
    if($rc -or !$msg.EndsWith("$image DONE=1")){throw "SRAM unconfirmed $label"}
    $match=[regex]::Matches($msg,'(?m)[/\\](wired_\d{8}_\d{6}_\d{3})\s*$')
    if($match.Count -ne 1){throw 'Programming receipt not unique'}
    $match[0].Groups[1].Value
}
function Test-Frames([string]$label,[string]$bundle,[int]$duration) {
    if($label -eq 'osr1'){
        $params=@("$PSScriptRoot/osr1_live_v10.py",'--bundle',$bundle)
        $kind='osrtrial'
    }else{
        $params=@("$PSScriptRoot/region_live_v10.py",'--image',$prior)
        $kind='regions'
    }
    Write-LinkStats ($label+'_begin')
    $lines=python -s -B -X utf8 -u @params --seconds $duration | Tee-Object -FilePath "$d/$label.log"
    $rc=$LASTEXITCODE
    Write-LinkStats ($label+'_end')
    $msg=$lines -join [Environment]::NewLine
    Write-Host $msg
    $match=[regex]::Matches($msg,"(?m)^("+$kind+"_\d{8}_\d{6}_\d{6})\s*$")
    if($rc -notin 0,2 -or $match.Count -ne 1){throw "No data $label"}
    $session=$match[0].Groups[1].Value
    $rec=Get-Content -Raw -LiteralPath "$archive/$session/summary.json" | ConvertFrom-Json
    $expected=if($label -eq 'osr1'){$Run}else{$prior}
    if($rec.image -ne $expected -or $rec.error -or $rec.metric -or !$rec.pass_region -or
       $rec.frames -lt 301 -or $rec.frames -ne $rec.region.matched){throw "Profile or C1/D1 verification failed $label"}
    Write-Host "$label $session receipt=$bundle transport=$($rec.transport) pass_region=$($rec.pass_region)"
    return $session
}
$done=0
$undoRequired=$false
Confirm-IdleReceivers
New-Item -ItemType File -Path $marker -Value $token | Out-Null
try {
    Confirm-IdleReceivers
    $first=Test-Frames 'before' $p.bundle $Seconds
    Confirm-IdleReceivers
    try {
        $undoRequired=$true
        $candidate=Invoke-VolatileLoad 'load_osr1_v10' $Run 'candidate'
        Start-Sleep -Seconds 5
        $sample=Test-Frames 'osr1' $candidate $Seconds
    }finally{
        if($undoRequired){
            $path="$d/candidate.log"
            $issued=$false
            if(Test-Path -LiteralPath $path){
                $m=[regex]::Match((Get-Content -LiteralPath $path -Raw | Out-String),'[/\\](wired_\d{8}_\d{6}_\d{3})')
                if($m.Success){$issued=Test-Path -LiteralPath "$archive/$($m.Groups[1].Value)/load.tcl"}
            }
            if($issued -or $candidate){
                $restored=Invoke-VolatileLoad 'load_paced_v10' $prior 'restore'
                Start-Sleep -Seconds 5
                $last=Test-Frames 'after' $restored $Seconds
                python -B -s -X utf8 "$PSScriptRoot/active_receiver_v10.py" --activate $restored $last
                if($LASTEXITCODE){throw 'Restored but receipt mismatch'}
            }else{Write-Host 'No load issued, prior SRAM intact'}
        }
    }
    if(!$last -or !$sample){throw 'Missing comparable receipts'}
    [PSCustomObject]@{current=$prior;candidate=$Run;before=$first;trial=$sample;after=$last;seconds=$Seconds;
     bundle=$candidate;rollback=$restored;metric=$false;flash=$false}|ConvertTo-Json|Set-Content -LiteralPath "$d/result.json"
    $done=1
}finally{
    if((Get-Content -LiteralPath $marker -Raw) -ceq $token){Remove-Item -LiteralPath $marker}
    Write-Output "display released $(Get-Date -Format o) comparison=$done"
}

