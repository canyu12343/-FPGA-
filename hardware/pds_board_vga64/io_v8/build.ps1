param([int]$WaitPid=0)
$ErrorActionPreference='Stop'
Set-Location "$PSScriptRoot/../../.."
$d="$PWD/.sim_out/v8/io_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -Type Directory "$d/src" | Out-Null
foreach($f in Get-Content "$PSScriptRoot/sources.txt"){Copy-Item -LiteralPath $f -Destination "$d/src"}
Copy-Item "$PSScriptRoot/build.tcl","$PSScriptRoot/io_v8.fdc","$PSScriptRoot/sources.txt" "$d/src"
Get-ChildItem "$d/src" -File | Get-FileHash | Export-Csv "$d/hashes.csv"
Set-Location $d
$locs=Get-Content src/io_v8.fdc | Where-Object {$_ -match 'PAP_IO_LOC'} | ForEach-Object {($_ -split ' ')[-1]}
if (($locs | Sort-Object -Unique).Count -ne $locs.Count){throw 'Pin conflict'}
"START $d"
if($WaitPid -and (Get-Process -Id $WaitPid -ErrorAction SilentlyContinue)){
    Wait-Process -Id $WaitPid -ErrorAction SilentlyContinue
}
& 'D:/PDS_2025.2/PDS_2025.2-ads/bin/pds_shell.exe' -file "$d/src/build.tcl" *> "$d/build.log"
$rc=$LASTEXITCODE
$ok=($rc -eq 0 -and !(Select-String -Quiet '^E:|DRC-20(18|64)|Adm-40(88|96)' build.log) -and (Select-String -Quiet 'IO_V8_COMPLETE' build.log) -and
 (Test-Path prj_tasks/pnr_1/generate_bitstream/io_v8.sbit) -and
 (Select-String -Quiet 'Design Summary .*All Constraints Met' prj_tasks/pnr_1/report_timing/io_v8.rtr))
"$(Get-Date -Format o) PDS internal timing pass=$ok rc=$rc" | Tee-Object status.txt
if(!$ok){exit 1}
