param([Parameter(Mandatory)][ValidatePattern('^(?:scene|optical|light|bus|preview|resync|rebuild|axial|cloud)_\d{8}_\d{6}_\d{6}_s[123]$')][string]$Run)
$ErrorActionPreference='Stop'
Set-Location -LiteralPath "$PSScriptRoot/../.."
$root=(Get-Location).Path
$source="$root/.sim_out/pds_v10/$Run"
$receipt=Get-Content -LiteralPath "$root/board_test_kit/results_v11/timing/$Run.json" -Raw|ConvertFrom-Json
if(!$receipt.pass_internal -or !$receipt.metric -or $receipt.run -ne $Run -or $receipt.epoch -notin (92,93,94,95,96,97,98,99)){throw "No route receipt"}
if(($receipt.epoch -eq 99) -ne $Run.StartsWith('cloud_')){throw 'Wrong epoch'}
$top="contest_board_v9"
$path="$root/.sim_out/v11/power_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
if(Get-Process -Name pds_shell -ErrorAction SilentlyContinue){throw 'Other PDS job is active'}
New-Item -Path $path -ItemType Directory | Out-Null
Write-Output $path
Copy-Item -LiteralPath "$PSScriptRoot/../v9_verify/postroute_power.tcl" -Destination "$path/estimate.tcl"
Copy-Item -LiteralPath "$PSScriptRoot/power_optics.ps1" -Destination "$path/power_optics.ps1"
$pnr="$source/prj_tasks/pnr_1"
$db="$pnr/place_route/$($top)_pnr.adf"
$rtr="$pnr/report_timing/$top.rtr"
$ror="$pnr/place_route/$top.ror"
if(!(Select-String -LiteralPath $rtr -Pattern 'Design Summary .*All Constraints Met' -Quiet)){throw "No timing closure"}
$before=Get-FileHash -LiteralPath $db,$rtr,$ror
$before|Export-Csv "$path/implementation.csv"
Copy-Item -LiteralPath $db -Destination "$path/final_pnr.adf"
if((Get-FileHash -LiteralPath "$path/final_pnr.adf").Hash -ne $before[0].Hash){throw "Staging failed"}
Set-Location $path
Get-FileHash -LiteralPath 'estimate.tcl','power_optics.ps1','final_pnr.adf' | Export-Csv hashes.csv
"$(Get-Date -Format o) START $Run" | Tee-Object status.log -Append
$params=@{
    FilePath='D:/PDS_2025.2/PDS_2025.2-ads/bin/pds_shell.exe'
    ArgumentList=@('-file',"$path/estimate.tcl")
    WorkingDirectory=$path
    RedirectStandardOutput="$path/power.log"
    RedirectStandardError="$path/power.err"
    WindowStyle='Hidden'
    PassThru=$true
}
$p=Start-Process @params
if(!$p.HasExited){$p.PriorityClass='BelowNormal'}
$p.WaitForExit()
foreach($item in $before){
    if((Get-FileHash -LiteralPath $item.Path).Hash -ne $item.Hash){throw "Input modified"}
}
$ok=($p.ExitCode -eq 0 -and (Select-String -LiteralPath power.log 'OSC9_POWER_DONE' -Quiet) -and
  !(Select-String -LiteralPath power.log -Pattern '^E:|Process "(Compile|Synthesize|Place|Route)" started' -Quiet) -and
  @(Get-ChildItem -Path $path -Recurse -File -Filter '*.ppr').Count -ge 1)
"$(Get-Date -Format o) POWER report produced=$ok rc=$($p.ExitCode)" | Tee-Object status.log -Append
if(!$ok){exit 1}
