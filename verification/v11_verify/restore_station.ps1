# Rebind one previously proven local station after power loss, with no flash writes.
[CmdletBinding()]
param([switch]$Program,[switch]$IsolatedCable,[ValidatePattern('^COM[1-9]\d{0,2}$')][string]$Uart='COM9')
Set-StrictMode -Version Latest
$ErrorActionPreference='Stop'
$root=(Resolve-Path -LiteralPath "$PSScriptRoot/../..").Path
if($Program -and !$IsolatedCable){throw 'Only the isolated bench is supported. Confirm the cable before programming.'}
if(!$Program -and $IsolatedCable){throw 'No -Program. Run without options for a preflight.'}
Push-Location -LiteralPath $root
try {
    if(Get-NetUDPEndpoint -LocalPort 52010 -ErrorAction SilentlyContinue){throw 'Close any UDP 52010 viewer first.'}
    $lookup=@"
import sys
from pathlib import Path
sys.path.insert(0,str(Path("verification/v11_verify").resolve()))
from live_binding import current,require
from region_live_v10 import port_check
binding,geom,_=current()
require(binding["epoch"] in (93,94,95,96,97,98,99) and geom.wire.epoch==binding["epoch"],"Unsupported SRAM session")
port_check()
print(binding["run"])
"@
    $run=$lookup | python -s -B -X utf8 -
    if($LASTEXITCODE -or @($run).Count -ne 1 -or $run -notmatch '^(?:scene|light|bus|preview|resync|rebuild|axial|cloud|screen|swift|guard30|guard42)_\d{8}_\d{6}_\d{6}_s[123]$'){throw 'Missing or changed station evidence. No fallback image.'}
    $nics=@(Get-NetAdapter -Physical | Where-Object {
       $_.Status -eq 'Up' -and $_.FullDuplex -and $_.LinkSpeed -eq '1 Gbps' -and $_.MediaType -eq '802.3' -and
       !(Get-NetRoute -InterfaceIndex $_.ifIndex -DestinationPrefix '0.0.0.0/0' -ErrorAction SilentlyContinue)
    })
    if($nics.Count -ne 1){throw 'Need exactly one isolated gigabit wired interface.'}
    $nic=$nics[0].ifIndex
    $ipv4=@(Get-NetIPAddress -InterfaceIndex $nic -AddressFamily IPv4)
    if($ipv4.Count -ne 1 -or $ipv4[0].AddressState -ne 'Preferred'){throw 'No unique ready IPv4 on the wired port.'}
    $gate=@('-NoProfile','-NonInteractive','-File',"$PSScriptRoot/load_scene.ps1",
            '-Interface',$nic,'-LocalAddress',$ipv4[0].IPAddress,'-Run',$run)
    Write-Host "Rechecking local timing, simulated streams, bitstream and calibrated profile for $run"
    if(!$Program){
        $rows=& pwsh.exe @gate
        if($LASTEXITCODE){throw 'Preflight failed.'}
        $m=$rows | ConvertFrom-Json
        if($m.run -ne $run -or !$m.pass_internal -or !$m.private){throw 'Unexpected approval.'}
        Write-Host "Verified E$($m.epoch), COM9 and the matching direct adapter. No JTAG command was issued."
        return
    }
    Write-Host 'Loading volatile SRAM only. Keep both cameras, COM9 and Ethernet attached.'
    $out=@(& pwsh.exe @gate -IsolatedCable -Program)
    if($LASTEXITCODE -or $out.Count -ne 2 -or !$out[1].EndsWith(" $run DONE=1")){throw 'SRAM confirmation failed. Inspect the latest wired session.'}
    $folder=(Resolve-Path -LiteralPath $out[0]).Path
    $wired=Split-Path -Path $folder -Leaf
    if($wired -notmatch '^wired_\d{8}_\d{6}_\d{3}$' -or $folder -ne (Join-Path $root "board_test_kit\results_v11\$wired")){throw 'Unexpected JTAG receipt.'}
    Write-Host 'DONE=1. Letting the cameras settle before checking the actual stream.'
    Start-Sleep -Seconds 7
    & python -s -B -X utf8 -u "$PSScriptRoot/bringup.py" $wired --seconds 24 --uart $Uart --activate
    if($LASTEXITCODE){throw 'Live evidence did not qualify this session. Do not use it as a measurement.'}
    Write-Host 'Board verified. Start OmniStereo.cmd live to view. Box accuracy still requires a reference.'
}
finally { Pop-Location }
