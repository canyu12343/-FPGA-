# Interactive display or bounded CLI test of the direct OSC9 stream only.
# This command never starts a programmer, changes the NIC, or opens a serial port.
param([switch]$Headless,[switch]$Check,[switch]$Classic,[ValidateRange(0,7200)][int]$Seconds=0)
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot/../..").Path
if($Headless -and !$Check -and !$Seconds){throw 'Select -Seconds for a bounded test'}
$paths=@('PYTHONPATH','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','OMP_NUM_THREADS')
$prior=@{}
foreach($k in $paths){$prior[$k]=[Environment]::GetEnvironmentVariable($k,'Process')}
Push-Location $root
try {
    $env:OPENBLAS_NUM_THREADS='1'
    $env:MKL_NUM_THREADS='1'
    $env:OMP_NUM_THREADS='1'
    $opts=@('--seconds',[string]$Seconds)
    $driver="$PSScriptRoot/station_meter.py"
    if(!$Headless){
        $env:PYTHONPATH="$root/.sim_out/v10/osc9_gui"
        if(!(Test-Path -LiteralPath "$env:PYTHONPATH/cv2/__init__.py")){
            throw 'Install the project wheel via pwsh -NoProfile -File verification/v10_verify/local_gui_v10.ps1 -Prepare -Check'
        }
        $driver=if($Classic){"$PSScriptRoot/hold_station.py"}else{"$PSScriptRoot/signal_station.py"}
        if(!$Classic){
            & python -s -B -X utf8 -c "import sys;sys.path.insert(0,'software/host_pc');from geometry_v10.input_v10 import library;library()"
            if($LASTEXITCODE){throw 'Prepare the local reader via pwsh -NoProfile -File verification/v10_verify/local_gui_v10.ps1 -Prepare -Check'}
        }
        $opts+='--gui'
    }
    if($Check){
        if(!$Headless){
            & pwsh -NoProfile -File "$PSScriptRoot/local_gui_v10.ps1" -Check
            if($LASTEXITCODE){throw 'Desktop dependencies failed'}
            & python -s -B -X utf8 "$driver" --test
            if($LASTEXITCODE){throw 'Window self-test failed'}
        }
        & python -s -B -X utf8 "$PSScriptRoot/station_meter.py" --test
        if($LASTEXITCODE){throw 'Meter self-test failed'}
        & python -s -B -X utf8 "$PSScriptRoot/wired_window.py" --test
        if($LASTEXITCODE){throw 'Accounting self-test failed'}
        return
    }
    $bound=[Net.NetworkInformation.IPGlobalProperties]::GetIPGlobalProperties().GetActiveUdpListeners()
    if($bound.Where({$_.Port -eq 52010}).Count){throw 'UDP 52010 is already in use. Switch to the existing viewer.'}
    Write-Host 'OSC9 / PG200   640x480 D96 Q6   UDP 52010   [Esc] close'
    Write-Host 'Only complete live frames are displayed. Diagnostic grid only, no mm.'
    & python -s -B -X utf8 -u "$driver" @opts
    $code=$LASTEXITCODE
    if($code -eq 2){Write-Warning 'The full session did not pass every continuity gate. See issues in the session summary.'}
    elseif($code){throw "Receiver failed with code $code"}
    exit $code
} finally {
    foreach($k in $paths){[Environment]::SetEnvironmentVariable($k,$prior[$k],'Process')}
    Pop-Location
}
