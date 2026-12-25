param([ValidateSet('winner','split')][string]$Design="winner")
$ErrorActionPreference='Stop'
. "$PSScriptRoot/stage_v10.ps1"
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$dir="$root/.sim_out/v10/fb_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
$src="$dir/src"
New-Item -ItemType Directory -Path "$src/fpga_core" | Out-Null
Copy-Item -LiteralPath "$root/hardware/fpga_core/sgm_feedback_v6.v","$root/hardware/fpga_core/sgm_min_$($Design)_v10.v" -Destination "$src/fpga_core"
Set-V10Feedback $src $Design
# Retain the independent scalar recurrence, reset/bubble and all-lane monitors.
$tb=Get-Content -LiteralPath "$PSScriptRoot/../v9_verify/tb_octet_v9.sv" -Raw
$hook='             if(dut.gen_ii1.cache.aux.octet[j]!==expect_min[6:0])$fatal(1,"octet %d %d",n,j);'
if(!$tb.Contains($hook)){throw 'Changed integer test'}
$extra=@'
             if (dut.gen_ii1.cache.aux.quartet[2*j] !== lo(63,lo(lo(old[8*j],old[8*j+1]),lo(old[8*j+2],old[8*j+3]))))
                $fatal(1,"quartet A %d %d",n,j);
             if (dut.gen_ii1.cache.aux.quartet[2*j+1] !== lo(63,lo(lo(old[8*j+4],old[8*j+5]),lo(old[8*j+6],old[8*j+7]))))
                $fatal(1,"quartet B %d %d",n,j);
'@
if($Design -eq 'split'){
    $extra=@'
             if (j%3==2)begin
                 expect_min=127;
                 for (k=8*j-16;k<8*j+8;k=k+1)expect_min=lo(expect_min,old[k]);
                 if(dut.gen_ii1.cache.aux.region[j/3]!==expect_min[7:0])
                     $fatal(1,"region %d %d",n,j/3);
                 if(dut.gen_ii1.cache.aux.result>63)$fatal(1,"overflow %d",n);
             end
'@
}
$label=if($Design -eq 'split'){'PASS V10 split minima'}else{'PASS V10 saturated quartet'}
$top="tb_$($Design)_v10"
$tb.Replace($hook,$extra).Replace('PASS V9 cached octet',$label).Replace('tb_octet_v9',$top) | Set-Content -LiteralPath "$src/tb.sv" -Encoding ascii
Get-ChildItem $src -Recurse -File | Get-FileHash | Export-Csv "$dir/inputs.csv"
$env:PATH="D:/cerc01/oss-cad-suite/bin;D:/cerc01/oss-cad-suite/lib;"+$env:PATH
Write-Output $dir
Set-Location $dir
iverilog -g2012 -s $top -o check.vvp src/fpga_core/sgm_feedback_v6.v src/tb.sv *>compile.log
if($LASTEXITCODE){throw 'compile error'}
vvp check.vvp | Tee-Object "$dir/test.log"
if($LASTEXITCODE -or !(Select-String -Path "$dir/test.log" -Pattern "^$label" -Quiet)){throw 'cache mismatch'}
foreach($item in Import-Csv "$dir/inputs.csv"){if((Get-FileHash $item.Path).Hash -ne $item.Hash){throw 'changed source'}}
