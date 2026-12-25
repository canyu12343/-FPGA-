# Serial PDS build only. Reduced priority by default. Never invokes a programmer.
param([int]$WaitPid=0,[ValidateRange(1,1000)][int]$Seed=1,
       [ValidateSet(16,32,64)][int]$Rows=16,[string]$Calibration,[string]$Audit,
       [ValidateRange(1,65535)][int]$Epoch=1,[switch]$Swap,[switch]$LimitedWorker)
$ErrorActionPreference='Stop'
Set-Location "$PSScriptRoot/../../.."
$self=[System.Diagnostics.Process]::GetCurrentProcess()
$limited=$LimitedWorker -and [Environment]::ProcessorCount -eq 16
if($limited){
    # On the development PC, leave the other 12 logical CPUs available to foreground tasks.
    $self.ProcessorAffinity=[IntPtr]0x1d00
    $self.PriorityClass='Normal'
}else{$self.PriorityClass='BelowNormal'}
$work=(Get-Location).Path
$phyProof='verification/board_test_kit/results_v9/phy_test_20261220_200925_670155.json'
python -s -B -X utf8 verification/v9_verify/test_phy_negotiated.py --check $phyProof
if($LASTEXITCODE){throw 'PHY waveform receipt is missing or differs'}
$baseline=@((Get-Content -LiteralPath 'hardware/pds_board_vga64/contest_live_v9/sources.txt') -replace '/io_v8/phy_v8.v','/gbe_v9/phy_v8.v')
if(($baseline -join '|') -cne ((Get-Content -LiteralPath "$PSScriptRoot/sources.txt") -join '|')){throw 'Unexpected changes in the live signal path'}
python -s -B -X utf8 verification/v9_verify/test_pair_boundary.py
if($LASTEXITCODE){throw 'Boundary setup verification failed'}
python -s -B -X utf8 verification/v9_verify/test_latency_uart.py
if($LASTEXITCODE){throw 'Time witness verification failed'}
python -s -B -X utf8 verification/v9_verify/test_latency_slots.py
if($LASTEXITCODE){throw 'Time ticket rollover or eviction verification failed'}
if(!$Calibration -and ($Swap -or $Rows -ne 16 -or $Epoch -ne 1)){
    throw 'Only the verified identity profile can be built without field calibration.'
}
if(!$Calibration -and $Audit){throw 'Unpaired capture audit'}
$d="$work/.sim_out/v9/gbe_pds_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -ItemType Directory "$d/src" | Out-Null
$files=@(Get-Content "$PSScriptRoot/sources.txt")+@('hardware/pds_board_vga64/io_v8/io_v8.fdc','hardware/pds_board_vga64/gbe_v9/build.tcl','hardware/pds_board_vga64/gbe_v9/sources.txt','hardware/pds_board_vga64/gbe_v9/build.ps1')
foreach($f in $files) {
    $p=(Resolve-Path -LiteralPath $f).Path
    if(!$p.StartsWith($work+'\',[StringComparison]::OrdinalIgnoreCase) -or (Test-Path -LiteralPath "$d/src/$(Split-Path $p -Leaf)")){throw "Bad source $f"}
    Copy-Item -LiteralPath $p -Destination "$d/src"
}
$argsProfile=@('--epoch',$Epoch,'--rows',$Rows)
if($Calibration){
    if(!$Audit -or $Swap){throw 'Physical calibration requires the matched capture audit and its own eye order'}
    $argsProfile+=@('--calibration',$Calibration,'--audit',$Audit)
} elseif($Swap){$argsProfile+='--swap'}
python -s -B -X utf8 verification/v9_verify/build_depth_profile.py "$d/src" @argsProfile
if($LASTEXITCODE){throw 'Profile not approved'}
$identity=Get-Content -Raw -Encoding utf8 -LiteralPath "$d/src/depth_profile.json" | ConvertFrom-Json
if(($identity.wire_id -eq 0xFADE0001L) -or ($identity.mode -notin @('diagnostic_identity','physical')) -or
   ($Calibration -and (!$identity.wire_id -or $identity.mode -ne 'physical')) -or
   (!$Calibration -and ($identity.wire_id -or $identity.mode -ne 'diagnostic_identity'))){
    throw 'Non-field simulation vector or invalid optical configuration'
}
Copy-Item -LiteralPath "verification/v9_verify/build_depth_profile.py","software/host_pc/calibration_pack_v9.py","verification/sim_python/calib_and_lut.py" -Destination "$d/src"
Copy-Item -LiteralPath $phyProof -Destination "$d/phy_test.json"
Get-ChildItem "$d/src" -File | Get-FileHash | Export-Csv "$d/hashes.csv"
Set-Location $d
$locs=Get-Content src/io_v8.fdc | Where-Object {$_ -match 'PAP_IO_LOC'} | ForEach-Object {($_ -split ' ')[-1]}
if ($locs.Count -ne 80 -or ($locs | Sort-Object -Unique).Count -ne 80){throw 'Pin map'}
$env:GBE_V9_SEED="$Seed"
"$(Get-Date -Format o) Snapshot $d seed=$Seed" | Tee-Object status.log
if($WaitPid -and (Get-Process -Id $WaitPid -ErrorAction SilentlyContinue)){
    "$(Get-Date -Format o) Queued until PID $WaitPid" | Tee-Object status.log -Append
    Wait-Process -Id $WaitPid -ErrorAction SilentlyContinue
}
foreach($row in Import-Csv "$d/hashes.csv"){
    if((Get-FileHash -LiteralPath $row.Path).Hash -ne $row.Hash){throw "Source snapshot changed"}
}
if(Get-Process -Name 'pds_shell' -ErrorAction SilentlyContinue){throw 'Another PDS implementation is running'}
"$(Get-Date -Format o) START" | Tee-Object status.log -Append
$p=Start-Process -FilePath 'D:/PDS_2025.2/PDS_2025.2-ads/bin/pds_shell.exe' -ArgumentList @('-file',"$d/src/build.tcl") `
   -WorkingDirectory $d -RedirectStandardOutput "$d/build.log" -RedirectStandardError "$d/build.err" -WindowStyle Hidden -PassThru
if(!$p.HasExited){
    if($limited){$p.ProcessorAffinity=[IntPtr]0x1d00;$p.PriorityClass='Normal'}
    else{$p.PriorityClass='BelowNormal'}
}
$p.WaitForExit()
$rc=$p.ExitCode
$ok=($rc -eq 0 -and !(Select-String -Quiet '^E:|DRC-20(18|64)|Adm-40(88|96)' build.log) -and (Select-String -Quiet 'GBE_V9_COMPLETE' build.log) -and
 (Test-Path prj_tasks/pnr_1/generate_bitstream/contest_board_v9.sbit) -and
 (Select-String -Quiet 'Design Summary .*All Constraints Met' prj_tasks/pnr_1/report_timing/contest_board_v9.rtr))
"$(Get-Date -Format o) PDS internal timing pass=$ok rc=$rc" | Tee-Object status.log -Append
if(!$ok){exit 1}
