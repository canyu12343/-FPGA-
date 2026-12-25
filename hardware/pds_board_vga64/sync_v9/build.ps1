# Serial PDS build only. Runs at reduced priority. Never invokes a programmer.
param([int]$WaitPid=0,[ValidateRange(1,1000)][int]$Seed=1)
$ErrorActionPreference='Stop'
Set-Location "$PSScriptRoot/../../.."
$work=(Get-Location).Path
$d="$work/.sim_out/v9/sync_pds_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -ItemType Directory "$d/src" | Out-Null
$files=@(Get-Content "$PSScriptRoot/sources.txt")+@('hardware/pds_board_vga64/sync_v9/sync_v9.fdc','hardware/pds_board_vga64/sync_v9/build.tcl','hardware/pds_board_vga64/sync_v9/sources.txt','hardware/pds_board_vga64/sync_v9/build.ps1')
foreach($f in $files) {
    $p=(Resolve-Path -LiteralPath $f).Path
    if(!$p.StartsWith($work+'\',[StringComparison]::OrdinalIgnoreCase) -or (Test-Path -LiteralPath "$d/src/$(Split-Path $p -Leaf)")){throw "Bad source $f"}
    Copy-Item -LiteralPath $p -Destination "$d/src"
}
Get-ChildItem "$d/src" -File | Get-FileHash | Export-Csv "$d/hashes.csv"
Set-Location $d
$locs=Get-Content src/sync_v9.fdc | Where-Object {$_ -match 'PAP_IO_LOC'} | ForEach-Object {($_ -split ' ')[-1]}
if ($locs.Count -ne 43 -or ($locs | Sort-Object -Unique).Count -ne 43){throw 'Pin map'}
if(Select-String -Quiet '^set_false_path.*get_clocks' src/sync_v9.fdc){throw 'Broad clock exception'}
if(@(Select-String '^create_clock ' src/sync_v9.fdc).Count -ne 3){throw 'Clock definition'}
$env:SYNC_V9_SEED="$Seed"
"$(Get-Date -Format o) Snapshot $d seed=$Seed" | Tee-Object status.log
if($WaitPid -and (Get-Process -Id $WaitPid -ErrorAction SilentlyContinue)){
    "$(Get-Date -Format o) Queued until PID $WaitPid" | Tee-Object status.log -Append
    Wait-Process -Id $WaitPid -ErrorAction SilentlyContinue
}
foreach($row in Import-Csv "$d/hashes.csv"){
    if((Get-FileHash -LiteralPath $row.Path).Hash -ne $row.Hash){throw "Source snapshot changed"}
}
"$(Get-Date -Format o) START" | Tee-Object status.log -Append
$p=Start-Process -FilePath 'D:/PDS_2025.2/PDS_2025.2-ads/bin/pds_shell.exe' -ArgumentList @('-file',"$d/src/build.tcl") `
   -WorkingDirectory $d -RedirectStandardOutput "$d/build.log" -RedirectStandardError "$d/build.err" -WindowStyle Hidden -PassThru
if(!$p.HasExited){$p.PriorityClass='BelowNormal'}
$p.WaitForExit()
$rc=$p.ExitCode
$ok=($rc -eq 0 -and !(Select-String -Quiet '^E:|DRC-20(18|64)|Adm-40(88|96)' build.log) -and (Select-String -Quiet 'SYNC_V9_COMPLETE' build.log) -and
 (Test-Path prj_tasks/pnr_1/generate_bitstream/dual_uart_sync_v9.sbit) -and
 (Select-String -Quiet 'Design Summary .*All Constraints Met' prj_tasks/pnr_1/report_timing/dual_uart_sync_v9.rtr))
"$(Get-Date -Format o) PDS internal timing pass=$ok rc=$rc" | Tee-Object status.log -Append
if(!$ok){exit 1}
