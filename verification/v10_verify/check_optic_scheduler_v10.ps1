param([Parameter(Mandatory)][ValidatePattern('^opticbench_[0-9]{8}_[0-9]{6}_[0-9]{3}$')][string]$Run)
$ErrorActionPreference="Stop"
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$top=(Resolve-Path "$root/.sim_out/v10/$Run").Path
$bin='D:/cerc01/oss-cad-suite/bin'
$env:PATH="$bin;D:/cerc01/oss-cad-suite/lib;"+$env:PATH
$test="$top/sched_$(Get-Date -Format yyyyMMdd_HHmmss_fff).vvp"
python -s -B -X utf8 "$PSScriptRoot/optic_bench_v10.py" verify $Run
if($LASTEXITCODE){throw 'Original test inputs unavailable'}
& "$bin/iverilog.exe" -g2012 -I "$top/src" -s tb_optic_schedule_v10 -o $test "$top/src/optic_schedule_v10.v" "$PSScriptRoot/tb_optic_schedule_v10.sv"
if($LASTEXITCODE){throw 'Icarus compile failed'}
& "$bin/vvp.exe" $test
if($LASTEXITCODE){throw 'Icarus schedule test failed'}
