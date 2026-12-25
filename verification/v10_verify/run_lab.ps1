# Separate lab-only bitstream. No hardware access beyond checking the dedicated NIC.
param([Parameter(Mandatory)][ValidatePattern('^lab_\d{8}_\d{6}_\d{6}$')][string]$Run,
      [Parameter(Mandatory)][int]$Interface,[Parameter(Mandatory)][string]$LocalAddress,
      [string]$WaitForBoard='', [switch]$Alongside)
$ErrorActionPreference='Stop'
$base=(Resolve-Path "$PSScriptRoot/../..").Path
$d="$base/.sim_out/pds_v10/$Run"
if(Test-Path "$d/build.log"){throw 'Already built'}
if($WaitForBoard) {
    if($WaitForBoard -notmatch '^board_\d{8}_\d{6}_\d{3}_s[123]$'){throw 'Invalid identifier'}
    $until=(Get-Date).AddMinutes(45)
    while(!(Test-Path "$base/.sim_out/pds_v10/$WaitForBoard/build.log")) {
        if((Get-Date) -gt $until){throw 'Earlier route not complete'}
        Start-Sleep -Seconds 6
    }
}
while((Get-CimInstance Win32_OperatingSystem).FreeVirtualMemory -lt 5200000) {Start-Sleep -Seconds 8}
if(!$Alongside -and (Get-Process pds_shell -ErrorAction SilentlyContinue)){ throw 'PDS in use' }
$a=Get-NetAdapter -InterfaceIndex $Interface
if($a.LinkSpeed -ne '1 Gbps' -or !$a.FullDuplex -or !((Get-NetIPAddress -InterfaceIndex $Interface -AddressFamily IPv4).IPAddress -eq $LocalAddress)){throw 'Receiver port changed'}
$env:PG200_LOCAL_MAC=$a.MacAddress
$env:GBE_V9_SEED=1
Set-Location $base
python -B -s -X utf8 "$PSScriptRoot/lab_validate_inputs.py" $LocalAddress $Run
if($LASTEXITCODE){throw 'Check failed'}
Set-Location $d
"$(Get-Date -Format o) BEGIN $Run" | Tee-Object status.log
& 'D:/PDS_2025.2/PDS_2025.2-ads/bin/pds_shell.exe' -file "$d/src/build.tcl" *> build.log
if($LASTEXITCODE -or !(Select-String -Pattern '^LAB_V10_COMPLETE' -Quiet -LiteralPath build.log)){throw 'PDS failed'}
"$(Get-Date -Format o) END $Run" |Tee-Object status.log -Append
