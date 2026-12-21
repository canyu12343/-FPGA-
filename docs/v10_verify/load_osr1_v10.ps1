# Only the qualified private OSR1 bitstream, only a single PG2L200H on a single cable.
param([Parameter(Mandatory)][ValidatePattern('^camera_\d{8}_\d{6}_\d{6}_s[123]$')][string]$Run,
      [Parameter(Mandatory)][int]$Interface,[Parameter(Mandatory)][string]$LocalAddress,
      [switch]$IsolatedCable,[switch]$Program)
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$a=Get-NetAdapter -InterfaceIndex $Interface
if($a.LinkSpeed -ne '1 Gbps' -or !$a.FullDuplex -or !((Get-NetIPAddress -InterfaceIndex $Interface -AddressFamily IPv4).IPAddress -eq $LocalAddress)){throw 'Not a direct live 1G port'}
if(Get-NetRoute -InterfaceIndex $Interface -DestinationPrefix '0.0.0.0/0' -ErrorAction SilentlyContinue){throw 'Unexpected LAN gateway'}
$env:PG200_LOCAL_MAC=$a.MacAddress
$row=python -s -B -X utf8 "$PSScriptRoot/osr1_board_v10.py" $LocalAddress $Run
if($LASTEXITCODE){throw 'Preflight failed'}
$data=$row|ConvertFrom-Json
if($data.epoch -lt 2 -or $data.epoch -gt 255 -or !$data.pass_internal -or $data.metric -or !$data.private -or $data.mode -ne 'osr1_diagnostic' -or $data.wire -ne 'OSR1' -or $data.epoch -ne 89 -or $data.port -ne 52010 -or $data.run -ne $Run){throw 'Wrong image'}
$bit=(Resolve-Path -LiteralPath $data.file).Path.Replace('\','/')
if(!$bit.EndsWith('/contest_board_v9.sbit') -or (Get-FileHash -LiteralPath $bit).Hash -ne $data.sha){throw 'Bad hash'}
$previous=(Get-Content -Raw -LiteralPath "$root/.sim_out/v10/active_grid_v10.json" | ConvertFrom-Json)
if ($previous.image -notmatch '^camera_\d{8}_\d{6}_\d{6}_s[123]$' -or $previous.epoch -ne 89 -or $previous.grid -ne $data.grid -or $previous.metric) {throw 'Active rollback profile does not match'}
$undoText=python -s -B -X utf8 "$PSScriptRoot/pace_board_v10.py" $LocalAddress $previous.image
if($LASTEXITCODE){throw 'Cannot validate prior OSC9 package'}
$undo=$undoText|ConvertFrom-Json
if(!$undo.paced -or $undo.run -ne $previous.image -or $undo.preceding -ne $data.preceding -or $undo.grid -ne $data.grid -or $undo.epoch -ne 89 -or !$undo.pass_internal -or $undo.mode -ne 'component_diagnostic' -or $previous.sha -ne $undo.sha -or (Get-FileHash -LiteralPath $undo.file).Hash -ne $undo.sha){throw 'Unverified OSC9 rollback image'}
if(!$Program){ Write-Output "PASS OSR1 private route, E89, receiver, OSC9 rollback hash";exit 0}
if(!(Test-Path -LiteralPath "$root/.sim_out/v10/portal.pause")){throw 'Pause receiver first'}
if(Get-NetUDPEndpoint -LocalPort 52010 -ErrorAction SilentlyContinue){throw 'A receiver is still active'}
if(!([System.IO.Ports.SerialPort]::GetPortNames() -contains 'COM9')){throw 'Missing COM9'}
if(!$IsolatedCable){throw 'Isolated port required for PG200 direct traffic'}
$bench="$root/board_test_kit/results_v10/wired_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -ItemType Directory $bench | Out-Null
Set-Location $bench
$row|Set-Content verified.json -Encoding utf8
Write-Output $bench
foreach($name in 'scan','load'){
    $cmd=@('cfg_scan_chain')
    if($name -eq 'load'){
        if((Get-FileHash -LiteralPath $bit).Hash -ne $data.sha){throw 'Image changed'}
        $cmd+=@("cfg_assign_file -file {$bit}",'cfg_program')
    }
    $cmd+='exit'
    $cmd | Set-Content -LiteralPath "$bench/$name.tcl" -Encoding ascii
    $tcl=("$bench/$name.tcl").Replace('\','/')
    & 'D:/PDS_2025.2/PDS_2025.2-ads/bin/cdt_cfg_shell.exe' -ip 127.0.0.1 -port 65510 -file $tcl *> "$name.log"
    $rc=$LASTEXITCODE
    $out=Get-Content -LiteralPath "$name.log" -Raw
    if($rc -ne 0 -or $out -match '(?m)^E:' -or $out -notmatch 'cfg_scan_chain successfully' -or
       [regex]::Matches($out,'(?m)^Cable index ').Count -ne 1 -or
       [regex]::Matches($out,'(?m)^PG2L200H\s*$').Count -ne 1 -or
       [regex]::Matches($out,'This device configure situation').Count -ne 1){throw 'Wrong cable or device'}
    if($name -eq 'load' -and ($out -notmatch 'cfg_program successfully' -or $out -notmatch 'The done bit is 1')){
        throw 'SRAM not confirmed'
    }
}
"$(Get-Date -Format o) $Run DONE=1" | Tee-Object result.txt
