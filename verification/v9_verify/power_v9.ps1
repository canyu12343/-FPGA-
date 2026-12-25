param(
 [ValidateSet('contest','live','gbe','sync','ii1')][string]$Target='contest',
 [string]$Run='contest_pds_20261220_145956_621',[int]$WaitPid=0,[switch]$LimitedWorker
)
$ErrorActionPreference='Stop'
$self=[System.Diagnostics.Process]::GetCurrentProcess()
$limited=$LimitedWorker -and [Environment]::ProcessorCount -eq 16
if($limited){
    $self.ProcessorAffinity=[IntPtr]0x1d00
    $self.PriorityClass='Normal'
}else{$self.PriorityClass='BelowNormal'}
Set-Location "$PSScriptRoot/../.."
$root=(Get-Location).Path
if($Target -eq 'ii1'){
    $source="$root/.sim_out/pds_v9/20261220_120744_850/720p96_ii1_v7_s1_9p500ns"
    $top="v6_top_inst"
} else {
    if($Run -notmatch "^$($Target)_pds_[0-9]{8}_[0-9]{6}_[0-9]{3}$"){throw "Not a station run"}
    $source="$root/.sim_out/v9/$Run"
    $top=if($Target -in @('contest','live','gbe')){"contest_board_v9"}else{"dual_uart_sync_v9"}
}
$path="$root/.sim_out/v9/power_$($Target)_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -Path $path -ItemType Directory | Out-Null
Write-Output $path
Copy-Item -LiteralPath "$PSScriptRoot/postroute_power.tcl" -Destination "$path/estimate.tcl"
Copy-Item -LiteralPath "$PSScriptRoot/power_v9.ps1" -Destination "$path/power_v9.ps1"
if($WaitPid -and (Get-Process -Id $WaitPid -ErrorAction SilentlyContinue)){
    "$(Get-Date -Format o) Queued until PID $WaitPid" | Tee-Object "$path/status.log"
    Wait-Process -Id $WaitPid -ErrorAction SilentlyContinue
}
if(Get-Process -Name pds_shell -ErrorAction SilentlyContinue){throw 'Another running PDS job, no concurrent launch'}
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
Get-FileHash -LiteralPath 'estimate.tcl','power_v9.ps1','final_pnr.adf' | Export-Csv hashes.csv
"$(Get-Date -Format o) START $Target" | Tee-Object status.log -Append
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
if(!$p.HasExited){
    if($limited){$p.ProcessorAffinity=[IntPtr]0x1d00;$p.PriorityClass='Normal'}
    else{$p.PriorityClass='BelowNormal'}
}
$p.WaitForExit()
foreach($item in $before){
    if((Get-FileHash -LiteralPath $item.Path).Hash -ne $item.Hash){throw "Input modified"}
}
$ok=($p.ExitCode -eq 0 -and (Select-String -LiteralPath power.log 'OSC9_POWER_DONE' -Quiet) -and
  !(Select-String -LiteralPath power.log -Pattern '^E:|Process "(Compile|Synthesize|Place|Route)" started' -Quiet) -and
  @(Get-ChildItem -Path $path -Recurse -File -Filter '*.ppr').Count -ge 1)
"$(Get-Date -Format o) POWER report produced=$ok rc=$($p.ExitCode)" | Tee-Object status.log -Append
if(!$ok){exit 1}
