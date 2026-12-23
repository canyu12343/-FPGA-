# Guard30 and guard42 have a shared optical parent. No device programming.
[CmdletBinding()]
param([Parameter(Mandatory)][ValidateSet('Stage','Route','Verify')][string]$Action,
      [Parameter(Mandatory)][int]$Interface,
      [Parameter(Mandatory)][string]$Run,
      [ValidateRange(1,3)][int]$Seed=1,
      [switch]$Panel,
      [ValidateSet('base','auto','instance','instance_prim')][string]$HudLogic='base')
Set-StrictMode -Version Latest
$ErrorActionPreference='Stop'
$root=(Resolve-Path -LiteralPath "$PSScriptRoot/../..").Path
$card=Get-NetAdapter -InterfaceIndex $Interface
$addresses=@(Get-NetIPAddress -AddressFamily IPv4 -InterfaceIndex $Interface)
if($card.Status -ne 'Up' -or $card.LinkSpeed -ne '1 Gbps' -or !$card.FullDuplex -or
   $card.MediaType -ne '802.3' -or !$card.HardwareInterface -or
   $addresses.Count -ne 1 -or $addresses[0].AddressState -ne 'Preferred' -or
   (Get-NetRoute -DestinationPrefix '0.0.0.0/0' -InterfaceIndex $Interface -ErrorAction SilentlyContinue)){
    throw 'Require an isolated full-duplex gigabit wired port with one IPv4 address'
}
$env:PG200_LOCAL_IP=$addresses[0].IPAddress
$env:PG200_LOCAL_MAC=$card.MacAddress
$oss=if($env:PG200_OSS){$env:PG200_OSS}else{'D:/cerc01/oss-cad-suite'}
if(!$env:IVERILOG){$env:IVERILOG="$oss/bin/iverilog.exe"}
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'

if($Action -eq 'Stage'){
    $generator=if($Panel){'guard_panel.py'}else{'hdmi_guard_build.py'}
    python -s -B -X utf8 "$PSScriptRoot/$generator" $Run --stage $Seed
    if($LASTEXITCODE){throw 'Assembly or elaboration failed'}
    exit 0
}
if($Run -cnotmatch '^guard(?:30|42)_\d{8}_\d{6}_\d{6}_s[123]$'){throw 'Invalid guard route'}
$d="$root/.sim_out/pds_v10/$Run"
python -s -B -X utf8 "$PSScriptRoot/guard_panel.py" $Run
if($LASTEXITCODE){throw 'Assembly changed'}
if($Action -eq 'Route'){
    foreach($n in @('build.log','status.log','prj_tasks')){
        if(Test-Path -LiteralPath "$d/$n"){throw 'Already started'}
    }
    if(Get-Process pds_shell -ErrorAction SilentlyContinue){throw 'PDS already running'}
    $exe=if($env:PG200_PDS){$env:PG200_PDS}else{'D:/PDS_2025.2/PDS_2025.2-ads/bin'}
    if(!(Test-Path -LiteralPath "$exe/pds_shell.exe")){throw 'Set PG200_PDS to the PDS binary directory'}
    if(([IO.DriveInfo]::new([IO.Path]::GetPathRoot($root))).AvailableFreeSpace -lt 10GB){throw 'Check free space'}
    $env:GBE_V9_SEED=$Run.Substring($Run.Length-1)
    $tcl="$d/src/build.tcl"
    if($HudLogic -ne 'base'){
        python -s -B -X utf8 "$PSScriptRoot/panel_route_profile.py" $Run --prepare $HudLogic
        if($LASTEXITCODE){throw 'Panel ROM or clock profile mismatch'}
        $tcl="$d/panel_implementation/run.tcl"
    }elseif(Test-Path -LiteralPath "$d/panel_implementation"){
        throw 'Unexpected implementation profile'
    }
    Push-Location -LiteralPath $d
    try{
        "$(Get-Date -Format o) START $Run" | Tee-Object status.log
        & "$exe/pds_shell.exe" -file $tcl *> build.log
        if($LASTEXITCODE -or !(Select-String -Pattern '^GBE_V9_COMPLETE' -Quiet -LiteralPath build.log)){
            "$(Get-Date -Format o) FAILED $Run" | Tee-Object status.log -Append
            throw 'PDS failed'
        }
        "$(Get-Date -Format o) DONE $Run" | Tee-Object status.log -Append
    }finally{Pop-Location}
}
