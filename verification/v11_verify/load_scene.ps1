# Only qualified private E93..E99 SRAM images, only a single PG2L200H on a single cable.
param([Parameter(Mandatory)][ValidatePattern('^(?:scene|light|bus|preview|resync|rebuild|axial|cloud|screen|swift|guard30|guard42)_\d{8}_\d{6}_\d{6}_s[123]$')][string]$Run,
      [Parameter(Mandatory)][int]$Interface,[Parameter(Mandatory)][string]$LocalAddress,
      [switch]$IsolatedCable,[switch]$Program)
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$a=Get-NetAdapter -InterfaceIndex $Interface
if($a.LinkSpeed -ne '1 Gbps' -or !$a.FullDuplex -or !((Get-NetIPAddress -InterfaceIndex $Interface -AddressFamily IPv4).IPAddress -eq $LocalAddress)){throw 'Not a direct live 1G port'}
if(Get-NetRoute -InterfaceIndex $Interface -DestinationPrefix '0.0.0.0/0' -ErrorAction SilentlyContinue){throw 'Unexpected LAN gateway'}
$env:PG200_LOCAL_MAC=$a.MacAddress
$kind=$Run.Split('_')[0]
if($Program -and $kind -eq 'preview'){throw 'E96 has a known last-row recovery error. Choose a qualified image.'}
$version=@{scene=93;light=94;bus=95;preview=96;resync=97;rebuild=97;axial=98;cloud=99;screen=99;swift=99;guard30=99;guard42=99}[$kind]
if($kind -in @("rebuild","axial","cloud","screen","swift","guard30","guard42")){$env:PG200_LOCAL_IP=$LocalAddress}
$row=python -s -B -X utf8 "$PSScriptRoot/${kind}_gate.py" $LocalAddress $Run --program-check
if($LASTEXITCODE){throw 'Preflight failed'}
$data=$row|ConvertFrom-Json
if(!$data.receipt -or $data.epoch -ne $version -or $data.measurement_verified -ne $false -or !$data.pass_internal -or !$data.metric -or !$data.private -or $data.mode -ne "${kind}_trial" -or $data.port -ne 52010 -or $data.run -ne $Run){throw 'Wrong image'}
$bit=(Resolve-Path -LiteralPath $data.file).Path.Replace('\','/')
if(!$bit.EndsWith('/contest_board_v9.sbit') -or (Get-FileHash -LiteralPath $bit).Hash -ne $data.sha){throw 'Bad hash'}
if(!$Program){$row;exit 0}
if(Get-NetUDPEndpoint -LocalPort 52010 -ErrorAction SilentlyContinue){throw 'UDP receiver active'}
if(!$IsolatedCable){throw 'Isolated port required for PG200 direct traffic'}
$bench="$root/board_test_kit/results_v11/wired_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -ItemType Directory $bench | Out-Null
$bin=if($env:PG200_PDS){$env:PG200_PDS}else{'D:/PDS_2025.2/PDS_2025.2-ads/bin'}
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
    & "$bin/cdt_cfg_shell.exe" -ip 127.0.0.1 -port 65510 -file $tcl *> "$name.log"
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
