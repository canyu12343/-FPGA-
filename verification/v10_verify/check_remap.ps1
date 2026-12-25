$ErrorActionPreference='Stop'
. "$PSScriptRoot/stage_v10.ps1"
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$dir="$root/.sim_out/v10/remap_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
$src="$dir/src"
New-Item -ItemType Directory -Path "$src/fpga_core" | Out-Null
Copy-Item -LiteralPath "$root/hardware/fpga_core/remap_bilinear.v","$root/hardware/fpga_core/remap_write_v10.vh" -Destination "$src/fpga_core"
Copy-Item -LiteralPath "$PSScriptRoot/tb_remap_write_v10.sv" -Destination $src
$old=Get-Content -LiteralPath "$src/fpga_core/remap_bilinear.v" -Encoding utf8 -Raw
$old.Replace('module remap_bilinear','module remap_ref') | Set-Content "$src/reference.v" -Encoding utf8NoBOM
Set-V10RemapStore $src
Get-ChildItem $src -Recurse -File | Get-FileHash | Export-Csv "$dir/inputs.csv"
$env:PATH="D:/cerc01/oss-cad-suite/bin;D:/cerc01/oss-cad-suite/lib;"+$env:PATH
Write-Output $dir
Set-Location $dir
foreach($c in @(@(32,24,8,90000),@(82,37,10,100000),@(1280,720,64,180000))){
    $w,$h,$r,$n=$c
    $params=@("-Ptb_remap_write_v10.W=$w","-Ptb_remap_write_v10.H=$h","-Ptb_remap_write_v10.R=$r","-Ptb_remap_write_v10.COUNT=$n")
    iverilog -g2012 -s tb_remap_write_v10 @params -o "check$w.vvp" src/reference.v src/fpga_core/remap_bilinear.v src/tb_remap_write_v10.sv
    if($LASTEXITCODE -ne 0){throw 'Compiler returned an error'}
    vvp "check$w.vvp" | Tee-Object "$dir/$w.log"
    if($LASTEXITCODE -ne 0 -or !(Select-String -Path "$dir/$w.log" -Pattern "PASS W=$w " -Quiet)){throw 'Remap mismatch'}
}
