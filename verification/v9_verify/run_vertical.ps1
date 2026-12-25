$ErrorActionPreference='Stop'
Set-Location "$PSScriptRoot/../.."
$env:PATH='D:/cerc01/oss-cad-suite/bin;D:/cerc01/oss-cad-suite/lib;'+$env:PATH
$job="$PWD/.sim_out/v9/vertical_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -ItemType Directory "$job/src" | Out-Null
$job
$inputs=@('hardware/fpga_core/sgm_vertical_v9.v','verification/v9_verify/tb_vertical_v9.sv','verification/v9_verify/run_vertical.ps1')
Get-FileHash -LiteralPath $inputs |Export-Csv "$job/inputs.csv"
foreach($f in $inputs){Copy-Item -LiteralPath $f -Destination "$job/src"}
Set-Location $job
iverilog -g2012 -s tb_vertical_v9 -o vertical.vvp src/sgm_vertical_v9.v src/tb_vertical_v9.sv *>compile.log
if($LASTEXITCODE){throw 'compile failed'}
$p=Start-Process -FilePath (Get-Command vvp.exe).Source -ArgumentList 'vertical.vvp' -WorkingDirectory $job -RedirectStandardOutput "$job/test.log" -RedirectStandardError "$job/test.err" -WindowStyle Hidden -PassThru
if(!$p.HasExited){$p.PriorityClass='BelowNormal'}
$p.WaitForExit()
Get-Content test.log
if($p.ExitCode -or !(Select-String -Quiet '^PASS sgm_vertical_v9' test.log) -or (Select-String -Quiet 'FATAL|ERROR' test.log,test.err)){throw "vertical mismatch"}
foreach($item in Import-Csv inputs.csv){
    if((Get-FileHash $item.Path).Hash -ne $item.Hash -or (Get-FileHash "src/$(Split-Path -Leaf $item.Path)").Hash -ne $item.Hash){throw 'input changed'}
}
'PASS'|Set-Content status.txt
