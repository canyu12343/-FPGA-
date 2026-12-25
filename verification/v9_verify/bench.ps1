# Deliberately separate deployment and receiver runs. Does not touch the Flash or NIC settings.
param([ValidateSet('Check','Load','Status','Pattern','Live')][string]$Mode='Check',
      [ValidateRange(3,3600)][int]$Seconds=30,[switch]$Preview,[switch]$IsolatedCable,
      [ValidatePattern('^[a-zA-Z0-9_-]{1,40}$')][string]$CalibSet)
$ErrorActionPreference='Stop'
Set-Location "$PSScriptRoot/../.."
$root=$PWD.Path
$stamp=Get-Date -Format yyyyMMdd_HHmmss_fff
$bench="$root/verification/board_test_kit/results_v9/bench_$stamp"
if($CalibSet){
    if($Mode -ne "Live"){throw "Use -CalibSet only in Live mode"}
    $bench="$root/verification/board_test_kit/results_v9/calib_$CalibSet/pose_$stamp"
}
New-Item -Type Directory $bench | Out-Null
"Recording in $bench"
$cfg='D:/PDS_2025.2/PDS_2025.2-ads/bin/cdt_cfg_shell.exe'
if($Mode -eq 'Status'){
    python -X utf8 -B -s software/host_pc/status_io_v8.py --out "$bench/serial.jsonl" --seconds $Seconds | Tee-Object "$bench/status.log"
    exit $LASTEXITCODE
}
if($Mode -in 'Pattern','Live'){
    $extra=@()
    if($Mode -eq 'Pattern'){$extra+='--pattern'}else{$extra+='--save';$extra+="$bench/pair";$extra+='--burst';$extra+='8' }
    if($Preview){$extra+='--preview'}
    python -X utf8 -B -s software/host_pc/udp_cam_v8.py --seconds $Seconds @extra | Tee-Object "$bench/network.log"
    exit $LASTEXITCODE
}
$evidence="$root/verification/board_test_kit/results_v9/native_io/board.json"
if(!(Test-Path -LiteralPath $evidence)){throw "No verified IO_V9 bench release yet. Use the separate V8 package until it is available."}
$eligibility=& python -B -s -X utf8 "$PSScriptRoot/report_io.py" --check
if($LASTEXITCODE){throw "Stale or failed V9 board gate"}
$report=Get-Content -Raw $evidence | ConvertFrom-Json
$report | Select-Object bench_eligible,all_seeds_passed,selected,bit,sha256 | Format-List
Get-NetAdapter -Physical | Format-Table Name,Status,LinkSpeed
Get-NetIPAddress -AddressFamily IPv4 | Where-Object { $_.IPAddress -like '192.168.77.*' } | Format-Table InterfaceAlias,IPAddress,PrefixLength
if(!$report.bench_eligible -or $eligibility -ne $report.sha256){throw "Unverified bitstream"}
$bit=(Resolve-Path -LiteralPath "$root/$($report.bit)").Path.Replace('\','/')
if((Get-FileHash -LiteralPath $bit).Hash -ne $report.sha256 -or !$bit.EndsWith('/io_v9.sbit')){throw "Bitstream mismatch"}
if($Mode -eq 'Check'){exit 0}
if(!$IsolatedCable){throw "Confirm the port is disconnected or directly wired to the test PC with -IsolatedCable"}
Copy-Item -LiteralPath $evidence -Destination "$bench/board.json"
Set-Location $bench
function Invoke-V9Cable([string]$name,[string[]]$commands){
    $file=("$bench/$name.tcl").Replace('\','/')
    $commands | Set-Content -LiteralPath $file -Encoding ascii
    & $cfg -ip 127.0.0.1 -port 65510 -file $file *> "$name.log"
    $rc=$LASTEXITCODE
    $log=Get-Content "$name.log" -Raw
    if($rc -ne 0 -or $log -match '(?m)^E:' -or $log -notmatch 'cfg_scan_chain successfully' -or
       [regex]::Matches($log,'(?m)^Cable index ').Count -ne 1 -or
       [regex]::Matches($log,'(?m)^PG2L200H\s*$').Count -ne 1 -or
       [regex]::Matches($log,'This device configure situation').Count -ne 1){throw "JTAG failed. See $bench/$name.log"}
    if($name -eq 'load' -and ($log -notmatch 'The done bit is 1' -or $log -notmatch 'cfg_program successfully')){throw 'Program failed'}
}
Invoke-V9Cable 'scan' @('cfg_scan_chain','exit')
Invoke-V9Cable 'load' @('cfg_scan_chain',"cfg_assign_file -file {$bit}",'cfg_program','exit')
"Loaded SRAM, DONE=1. Evidence $bench"
