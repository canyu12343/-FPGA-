# Build only. Produces a private diagnostic image in the ignored PDS output tree.
param([Parameter(Mandatory)][ValidatePattern('^camera_\d{8}_\d{6}_\d{6}_s[123]$')][string]$Run,
      [Parameter(Mandatory)][int]$Interface,[Parameter(Mandatory)][string]$LocalAddress,
      [int]$WaitPid=0)
$ErrorActionPreference='Stop'
$base=(Resolve-Path "$PSScriptRoot/../..").Path
$d="$base/.sim_out/pds_v10/$Run"
if((Test-Path "$d/build.log") -or (Test-Path "$d/status.log")){throw 'Already launched'}
if($WaitPid -and (Get-Process -Id $WaitPid -ErrorAction SilentlyContinue)){
    Wait-Process -Id $WaitPid -ErrorAction SilentlyContinue
}
$headroom=6000000

while((Get-CimInstance Win32_OperatingSystem).FreeVirtualMemory -lt $headroom -or
      ((Get-Process pds_shell -ErrorAction SilentlyContinue))){Start-Sleep -Seconds 15}
if((Get-PSDrive D).Free -lt 10GB){throw 'Low disk space'}
$a=Get-NetAdapter -InterfaceIndex $Interface
if(-not(Get-NetIPAddress -InterfaceIndex $Interface -IPAddress $LocalAddress -ErrorAction SilentlyContinue)){throw 'Local address mismatch'}
if(!($a.MacAddress) -or (Get-NetRoute -InterfaceIndex $Interface -DestinationPrefix '0.0.0.0/0' -ErrorAction SilentlyContinue)){
    throw 'Use the dedicated port'
}
$env:PG200_LOCAL_MAC=$a.MacAddress
$env:GBE_V9_SEED=$Run.Substring($Run.Length-1)
Set-Location $base
python -B -s -X utf8 "$PSScriptRoot/osr1_board_v10.py" $LocalAddress $Run --check
if($LASTEXITCODE){throw 'Check failed'}
Set-Location $d
"$(Get-Date -Format o) START $Run" | Tee-Object status.log
& 'D:/PDS_2025.2/PDS_2025.2-ads/bin/pds_shell.exe' -file "$d/src/build.tcl" *> build.log
if($LASTEXITCODE -or !(Select-String -Pattern '^GBE_V9_COMPLETE' -Quiet -LiteralPath build.log)){throw 'PDS failed'}
"$(Get-Date -Format o) DONE $Run" |Tee-Object status.log -Append
python -B -s -X utf8 "$PSScriptRoot/osr1_board_v10.py" $LocalAddress $Run --save
if($LASTEXITCODE){throw 'Post-route qualification failed'}
