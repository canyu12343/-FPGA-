# Run stages independently. Only the Load action may program volatile SRAM.
[CmdletBinding()]
param(
 [Parameter(Mandatory)][ValidateSet('Stage','Pins','Route','Report','Preflight','Load')][string]$Action,
 [Parameter(Mandatory)][int]$Interface,
 [ValidateRange(1,3)][int]$Seed=1,
 [string]$Run,
 [switch]$IsolatedCable
)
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
    if($Run){throw 'Stage requires a new folder'}
    python -s -B -X utf8 "$PSScriptRoot/portable_e97.py" --stage $Seed
    if($LASTEXITCODE){throw 'Assembly or elaboration failed'}
    exit 0
}
if($Run -cnotmatch '^rebuild_\d{8}_\d{6}_\d{6}_s[123]$'){throw 'Supply the exact new project ID'}
$d="$root/.sim_out/pds_v10/$Run"
python -s -B -X utf8 "$PSScriptRoot/portable_e97.py" --verify $Run
if($LASTEXITCODE){throw 'Source or receiver changed'}
if($Action -eq 'Pins'){
    & pwsh.exe -NoProfile -NonInteractive -File "$PSScriptRoot/build_same_camera.ps1" -Run $Run
    if($LASTEXITCODE){throw 'DVP pin validation failed'}
    exit 0
}
if($Action -in @('Load','Preflight')){
    $load=@('-NoProfile','-NonInteractive','-File',"$PSScriptRoot/load_scene.ps1",'-Run',$Run,
            '-Interface',$Interface,'-LocalAddress',$env:PG200_LOCAL_IP)
    if($Action -eq 'Load'){
        if(!$IsolatedCable){throw 'Dedicated cable confirmation required'}
        $load+=@('-IsolatedCable','-Program')
        & pwsh.exe @load
    }else{ & pwsh.exe @load | Out-Null }
    if($LASTEXITCODE){throw 'Routing or device gate failed'}
    if($Action -eq 'Preflight'){Write-Output "VERIFIED $Run, SRAM untouched"}
    exit 0
}
if($Action -eq 'Route'){
    python -s -B -X utf8 "$PSScriptRoot/rebuild_gate.py" $env:PG200_LOCAL_IP $Run --pre
    if($LASTEXITCODE){throw 'Pin validation gate failed'}
    foreach($n in @('build.log','status.log','prj_tasks')){
        if(Test-Path -LiteralPath "$d/$n"){throw 'Already started'}
    }
    if(Get-Process pds_shell -ErrorAction SilentlyContinue){throw 'PDS already running'}
    $exe=if($env:PG200_PDS){$env:PG200_PDS}else{'D:/PDS_2025.2/PDS_2025.2-ads/bin'}
    if(!(Test-Path -LiteralPath "$exe/pds_shell.exe")){throw 'Set PG200_PDS to the PDS binary directory'}
    if(([IO.DriveInfo]::new([IO.Path]::GetPathRoot($root))).AvailableFreeSpace -lt 10GB){throw 'Check free space'}
    $env:GBE_V9_SEED=$Run.Substring($Run.Length-1)
    Push-Location -LiteralPath $d
    try{
        "$(Get-Date -Format o) START $Run" | Tee-Object status.log
        & "$exe/pds_shell.exe" -file "$d/src/build.tcl" *> build.log
        if($LASTEXITCODE -or !(Select-String -Pattern '^GBE_V9_COMPLETE' -Quiet -LiteralPath build.log)){
            "$(Get-Date -Format o) FAILED $Run" | Tee-Object status.log -Append
            throw 'PDS failed'
        }
        "$(Get-Date -Format o) DONE $Run" | Tee-Object status.log -Append
    }finally{Pop-Location}
    exit 0
}
python -s -B -X utf8 "$PSScriptRoot/rebuild_gate.py" $env:PG200_LOCAL_IP $Run --save
if($LASTEXITCODE){throw 'Post-route validation failed'}
