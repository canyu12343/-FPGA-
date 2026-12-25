param([switch]$Swap,[switch]$Smoke,[int]$Rows=16,[int]$WaitPid=0)
$ErrorActionPreference='Stop'
Set-Location "$PSScriptRoot/../.."
$env:PATH='D:/computer/mingw64/bin;D:/cerc01/oss-cad-suite/bin;'+$env:PATH
$env:VERILATOR_ROOT='D:/cerc01/oss-cad-suite/share/verilator'
$inc="$env:VERILATOR_ROOT/include"
$d="$PWD/.sim_out/v9/depth_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -ItemType Directory "$d/src","$d/obj" | Out-Null
Write-Output $d
$src=@(Get-Content hardware/pds_board_vga64/depth_v9/sources.txt|Where-Object {$_ -notlike '*/io_clocks_v8.v'})
$src+=@('hardware/pds_board_vga64/depth_v9/sources.txt','verification/v9_verify/tb_depth_stream_v9.sv',
    'verification/v9_verify/sim_depth_stream_v9.cpp','verification/v9_verify/run_depth_stream.ps1','verification/v9_verify/build_depth_profile.py',
    'software/host_pc/calibration_pack_v9.py','verification/sim_python/calib_and_lut.py')
foreach($f in $src){Copy-Item -LiteralPath $f -Destination "$d/src"}
$cfg=@('--rows',$Rows)
if($Swap){$cfg+='--swap'}
python -s -B -X utf8 verification/v9_verify/build_depth_profile.py "$d/src" @cfg
if($LASTEXITCODE){throw 'profile'}
$stimuli=0..2|ForEach-Object {"$PWD/.sim_out/v9/optical_train/near_vga/view_00$_.npz"}
Get-FileHash -Path $stimuli|Export-Csv "$d/stimuli.csv"
python -s -B -X utf8 -c 'import numpy as n,sys; dat=n.stack([n.load(f)[eye] for f in sys.argv[2:] for eye in ("left","right")]); assert dat.dtype==n.uint8 and dat.shape==(6,480,640);dat.tofile(sys.argv[1])' "$d/stimulus.bin" @stimuli
if($LASTEXITCODE){throw 'optical stimulus'}
Get-ChildItem "$d/src" -File|Get-FileHash|Export-Csv "$d/hashes.csv"
if($WaitPid -and (Get-Process -Id $WaitPid -ErrorAction SilentlyContinue)){Wait-Process -Id $WaitPid -ErrorAction SilentlyContinue}
Set-Location $d
$files=(Get-ChildItem "$d/src" -Filter "*.v" -File).FullName
verilator_bin.exe --cc --Mdir "$d/obj" --top-module tb_depth_stream_v9 "-I$d/src" -Wno-WIDTH -Wno-CASEINCOMPLETE -Wno-UNSIGNED -Wno-CMPCONST -Wno-UNUSED -Wno-DECLFILENAME -Wno-BLKSEQ -Wno-PINMISSING -Wno-MULTIDRIVEN -Wno-LATCH src/tb_depth_stream_v9.sv @files *>&1 | Tee-Object verilate.log
if($LASTEXITCODE){throw 'verilation'}
$cpp=(Get-ChildItem "$d/obj" -Filter "*.cpp" -File).FullName
g++.exe -std=c++17 -O2 -Wno-attributes -I"$d/obj" -I"$inc" -I"$inc/vltstd" src/sim_depth_stream_v9.cpp "$inc/verilated.cpp" "$inc/verilated_threads.cpp" @cpp -lpsapi -o run.exe *>&1 | Tee-Object compile.log
if($LASTEXITCODE){throw 'compilation'}
$matrix=@('3 3100 0')
if(!$Smoke){$matrix+=@('4 -3100 1','4 134 2','3 -2900 3')}
$failed=0
foreach($case in $matrix){
    $params=$case.Split(' ')
    $label=$case.Replace(' ','_')
    New-Item -Type Directory "$d/$label" | Out-Null
    Set-Location "$d/$label"
    Write-Output $label
    & "$d/run.exe" @params ([int]$Swap.IsPresent) "$d/stimulus.bin" *>&1|Tee-Object run.log
    if($LASTEXITCODE){$failed++;break}
}
"failed=$failed" | Set-Content "$d/status.txt"
if($failed){throw 'RTL failed'}
