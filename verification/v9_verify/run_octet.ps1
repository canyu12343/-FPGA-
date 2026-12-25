# Local reference test. Single low-priority worker, no synthesis, no camera.
$ErrorActionPreference="Stop"
Set-Location "$PSScriptRoot/../.."
. "$PSScriptRoot/stage_feedback.ps1"
$env:PATH="D:/cerc01/oss-cad-suite/bin;D:/cerc01/oss-cad-suite/lib;"+$env:PATH
$d="$PWD/.sim_out/v9/oct8_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -ItemType Directory "$d/src/fpga_core" | Out-Null
$d
$files=@('hardware/fpga_core/sgm_feedback_v6.v','hardware/fpga_core/sgm_min_octet_v9.v')
Get-FileHash ($files+@('verification/v9_verify/tb_octet_v9.sv','verification/v9_verify/stage_feedback.ps1','verification/v9_verify/run_octet.ps1'))|Export-Csv "$d/inputs.csv"
foreach($x in $files){Copy-Item -LiteralPath $x -Destination "$d/src/$x"}
Copy-Item -LiteralPath verification/v9_verify/tb_octet_v9.sv -Destination "$d/src"
Set-V9FeedbackSnapshot "$d/src" 3
Set-Location $d
Get-ChildItem -LiteralPath "$d/src" -Recurse -File|Get-FileHash|Export-Csv "$d/sources.csv"
iverilog -g2012 -s tb_octet_v9 -o check.vvp src/fpga_core/sgm_feedback_v6.v src/tb_octet_v9.sv *>compile.log
if($LASTEXITCODE){throw "compilation failed"}
$p=Start-Process -FilePath (Get-Command vvp.exe).Source -ArgumentList 'check.vvp' -WorkingDirectory $d -RedirectStandardOutput "$d/test.log" -RedirectStandardError "$d/test.err" -PassThru -WindowStyle Hidden
if(!$p.HasExited){$p.PriorityClass='BelowNormal'}
$p.WaitForExit()
if($p.ExitCode -or !(Select-String -Quiet '^PASS V9 cached octet' test.log) -or (Select-String -Quiet 'FATAL|ERROR' test.log,test.err)){throw "cache mismatch"}
foreach($item in Import-Csv "$d/inputs.csv"){if((Get-FileHash $item.Path).Hash -ne $item.Hash){throw 'input changed'}}
"PASS"|Set-Content "$d/status.txt"
Get-Content "$d/test.log"
