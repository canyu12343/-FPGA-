# Consume the *actual compiled* RTL from a selected PDS snapshot.
param([Parameter(Mandatory)][ValidatePattern('^\d{8}_\d{6}_\d{3}$')][string]$Run,
      [ValidateRange(1,30)][int]$Frames=30,[switch]$StageOnly,[int]$WaitPid=0)
$ErrorActionPreference='Stop'
$me=Get-Process -Id $PID
$me.PriorityClass='BelowNormal'
$me.ProcessorAffinity=0x4000
. "$PSScriptRoot/../v9_verify/stage_grid.ps1"
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$veril="D:/cerc01/oss-cad-suite/bin/verilator_bin.exe"
$vinc="D:/cerc01/oss-cad-suite/share/verilator/include"
$gpp="D:/computer/mingw64/bin/g++.exe"
$env:PATH="D:/computer/mingw64/bin;D:/cerc01/oss-cad-suite/bin;"+$env:PATH
$env:VERILATOR_ROOT="D:/cerc01/oss-cad-suite/share/verilator"
$pnr="$root/.sim_out/pds_v10/$Run"
$meta=Get-Content "$pnr/strategy.json" -Raw|ConvertFrom-Json
if($meta.run -ne $Run -or !$meta.grid -or !$meta.curve){throw 'Unexpected PDS profile'}
$stamp=Get-Date -Format yyyyMMdd_HHmmss_fff
$job="$root/.sim_out/v10/A3_$stamp"
$src="$job/src"
$prep="$root/.sim_out/v9/a3_v10_$stamp/src"
$res="$root/board_test_kit/results_v10/A3_$stamp"
New-Item -ItemType Directory -Path "$src/fpga_core","$src/fpga_sys","$prep/fpga_sys","$prep/docs/v7_verify",$res | Out-Null
Write-Output $res
$rtl=@(
    "fpga_core/grid_lut_interp.v","fpga_core/remap_bilinear.v","fpga_core/ad_census7_omni.v",
    "fpga_core/fwd_line_swap_v5.v","fpga_core/sgm_feedback_v5.v","fpga_core/sgm_feedback_v6.v",
    "fpga_core/sgm_5path_wta_fused.v","fpga_core/log2_q16_v5.v","fpga_core/zncc11_refine_v6.v",
    "fpga_core/plane_gate_v5.v","fpga_core/hole_fill_guided.v","fpga_core/ccl_3d_locator.v",
    "fpga_sys/stereo_sync_align.v","fpga_sys/obstacle_5sector.v","fpga_sys/crc16_ccitt.v",
    "fpga_sys/udp_ipg_pacer.v","fpga_sys/udp_packet_framer.v","fpga_sys/turbo_cmap_lut.v",
    "fpga_sys/hdmi_hud_quad.v","fpga_sys/rect_join_v6.v","fpga_sys/remap_scheduler_v6.v",
    "fpga_sys/grid_commit_v9.v","fpga_sys/stereo_vision_top.v"
)
foreach($row in (Import-Csv "$pnr/sources.csv")){
    if((Get-FileHash -LiteralPath $row.Path).Hash -ne $row.Hash){throw "Stale synthesis input $($row.Path)"}
}
foreach($name in ($rtl+@('production_config_v7.json'))){
    Copy-Item -LiteralPath "$pnr/src/$name" -Destination "$src/$name"
}
# Use the unmodified v9 scoreboard patch. It must agree with the staged grid.
Copy-Item -LiteralPath "$root/hardware/fpga_sys/stereo_vision_top.v" -Destination "$prep/fpga_sys"
Copy-Item -LiteralPath "$src/production_config_v7.json","$root/verification/v7_verify/sim_720p_verilator_v7.cpp" -Destination "$prep/docs/v7_verify"
Set-V9IdentityGridSnapshot $prep
if((Get-FileHash "$prep/fpga_sys/stereo_vision_top.v").Hash -ne (Get-FileHash "$src/fpga_sys/stereo_vision_top.v").Hash){throw 'Grid mismatch'}
Copy-Item -LiteralPath "$prep/docs/v7_verify/sim_720p_verilator_v7.cpp" -Destination $src
Get-ChildItem $src -Recurse -File | Get-FileHash | Export-Csv "$res/hashes.csv"
$cfg=Get-Content -Raw "$src/production_config_v7.json" | ConvertFrom-Json
if($cfg.USE_SWAP_BUF -ne 1 -or $cfg.FRAC -ne 6 -or $cfg.DMAX -ne 96){throw 'Wrong production mode'}
$params=@($cfg.psobject.Properties | ForEach-Object {"-G$($_.Name)=$($_.Value)"}) + "-GFB_MODE_II2=0"
$params|Set-Content "$res/swap1_II1_params.txt"
$rtl | Set-Content "$res/compiled.txt"
@{pnr=$Run;frames=$Frames;top='stereo_vision_top';job=$job;time=(Get-Date -Format o)}|ConvertTo-Json|Set-Content "$res/strategy.json"
if($StageOnly){exit 0}
if($WaitPid -and (Get-Process -Id $WaitPid -ErrorAction SilentlyContinue)){Wait-Process -Id $WaitPid -ErrorAction SilentlyContinue}
while((Get-CimInstance Win32_OperatingSystem).FreeVirtualMemory -lt 3MB){Start-Sleep -Seconds 60}
if((Get-PSDrive D).Free -lt 8GB){throw 'Insufficient disk space'}
Set-Location $src
$obj="$job/veril"
New-Item -ItemType Directory -Path $obj|Out-Null
"$(Get-Date -Format o) VERILATE"|Tee-Object "$res/progress.log"
$warnings=@('-Wno-WIDTH','-Wno-CASEINCOMPLETE','-Wno-UNSIGNED','-Wno-CMPCONST','-Wno-UNUSED','-Wno-UNOPTFLAT','-Wno-DECLFILENAME','-Wno-BLKSEQ','-Wno-LATCH')
& $veril -DV7_CHECK --cc --Mdir $obj --top-module stereo_vision_top @warnings @params $rtl *> "$res/swap1_II1_verilate.log"
if($LASTEXITCODE -ne 0){throw 'Verilator failed'}
$cpp=Get-ChildItem -Path $obj -Filter "*.cpp"|ForEach-Object FullName
$exe="$obj/check.exe"
"$(Get-Date -Format o) COMPILE"|Tee-Object "$res/progress.log" -Append
& $gpp -Wno-attributes -O2 -std=c++17 -I"$obj" -I"$vinc" -I"$vinc/vltstd" "$src/sim_720p_verilator_v7.cpp" "$vinc/verilated.cpp" "$vinc/verilated_threads.cpp" $cpp -lpsapi -o $exe *> "$res/swap1_II1_gpp.log"
if($LASTEXITCODE -ne 0){throw 'C++ compilation failed'}
"$(Get-Date -Format o) SIMULATE"|Tee-Object "$res/progress.log" -Append
& $exe $Frames *>&1| Tee-Object "$res/swap1_II1_run.log"
if($LASTEXITCODE -ne 0){throw 'Frame simulation failed'}
foreach($row in (Import-Csv "$res/hashes.csv")){
    if((Get-FileHash $row.Path).Hash -ne $row.Hash){throw 'Simulation input changed'}
}
if((Select-String -Path "$res/swap1_II1_run.log" -Pattern '^frame=\d+ ok=1 ').Count -ne $Frames){throw 'Frame count mismatch'}
'failed=0'|Set-Content "$res/status.txt"
if($Frames -eq 30) {
    python -s -B -X utf8 "$PSScriptRoot/frame_check.py" "A3_$stamp"
    if($LASTEXITCODE){throw 'Prior results mismatch'}
}
"$(Get-Date -Format o) DONE"|Tee-Object "$res/progress.log" -Append
