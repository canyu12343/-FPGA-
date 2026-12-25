# Replicate a routed seed-1 experiment. The worktree may already contain other changes.
param(
    [Parameter(Mandatory)][ValidatePattern('^\d{8}_\d{6}_\d{3}$')][string]$First,
    [Parameter(Mandatory)][ValidatePattern('^A3_\d{8}_\d{6}_\d{3}$')][string]$Frames,
    [ValidateSet(1,2,3)][int[]]$Seeds=@(2,3),
    [int]$WaitPid=0,[switch]$CheckOnly,[switch]$LimitedWorker
)
$ErrorActionPreference='Stop'
if($LimitedWorker -and [Environment]::ProcessorCount -eq 16){
    $self=[System.Diagnostics.Process]::GetCurrentProcess()
    $self.ProcessorAffinity=[IntPtr]0x1d00
    $self.PriorityClass='Normal'
}
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$base=(Resolve-Path "$root/.sim_out/pds_v9/$First").Path
$ref=(Resolve-Path "$base/src").Path
$source=Import-Csv -LiteralPath "$base/sources.csv"
if ($source.Length -lt 25){throw "Partial source manifest"}
foreach($item in $source) {
    $p=(Resolve-Path -LiteralPath $item.Path).Path
    if (!$p.StartsWith($ref+'\',[StringComparison]::OrdinalIgnoreCase)){throw "Unexpected source $p"}
    if((Get-FileHash -LiteralPath $p).Hash -ne $item.Hash){throw "Source changed $p"}
}
$strategy=(Get-Content "$base/strategy.txt" -Raw).Trim()
if($strategy -notmatch 'ii1_period_ps=(\d+)$'){throw 'Missing clock'}
$clock=([int]$Matches[1]/1000.0).ToString('F3',[Globalization.CultureInfo]::InvariantCulture)
$original=$ref.Replace('\','/')
$script=Get-Content -LiteralPath "$ref/build_v7.tcl" -Raw
if (!$script.Contains($original+'/')){throw 'Expected absolute snapshot root'}
python -B -s "$PSScriptRoot/compare_frames.py" $Frames $First
if($LASTEXITCODE){throw 'Source or simulation comparison failed'}
if($CheckOnly){return}
$r=Get-Content "$root/verification/board_test_kit/results_v9/timing/$($First)_s1.json" -Raw | ConvertFrom-Json
if(!$r.passed -or $r.period_ns -ne [double]$clock){throw 'Verify seed 1 first'}
if(($Seeds|Sort-Object -Unique|Measure-Object).Count -ne $Seeds.Length){throw 'Duplicate seeds'}
$run=Join-Path $root ".sim_out/pds_v9/$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
$src=Join-Path $run 'src'
New-Item -ItemType Directory -Path $src | Out-Null
foreach($item in $source) {
    $suffix=$item.Path.Substring($ref.Length+1)
    $target=Join-Path $src $suffix
    New-Item -ItemType Directory -Force -Path (Split-Path $target) | Out-Null
    if($suffix -eq 'build_v7.tcl'){
        $script.Replace($original+'/',$src.Replace('\','/')+'/') | Set-Content -LiteralPath $target -NoNewline -Encoding ascii
    } else {
        Copy-Item -LiteralPath $item.Path -Destination $target
        if ((Get-FileHash -LiteralPath $target).Hash -ne $item.Hash){throw 'Copy verification failed'}
    }
}
Get-ChildItem -LiteralPath $src -Recurse -File | Get-FileHash | Export-Csv "$run/sources.csv"
$strategy | Set-Content "$run/strategy.txt"
"$First $Frames" | Set-Content "$run/replicated_from.txt"
$env:V7_OUT_ROOT=$run.Replace('\','/')
$env:V7_SYN_ONLY=0
$env:V7_TAG=''
$env:V7_MODE='720p96_ii1_v7'
$env:V7_CLOCK_NS=$clock
Set-Location $run
python -B -s "$PSScriptRoot/compare_frames.py" $Frames (Split-Path $run -Leaf) --save
if($LASTEXITCODE){throw 'Replicate verification failed'}
if($WaitPid -and (Get-Process -Id $WaitPid -ErrorAction SilentlyContinue)){
    "$(Get-Date -Format o) QUEUED until PID $WaitPid" | Tee-Object "$run/status.log" -Append
    Wait-Process -Id $WaitPid -ErrorAction SilentlyContinue
}
$failed=0
foreach($seed in $Seeds){
    if(Get-Process -Name pds_shell -ErrorAction SilentlyContinue){throw 'Another running PDS job, no concurrent launch'}
    $env:V7_SEED=$seed
    $log="$run/ii1-$seed.log"
    "$(Get-Date -Format o) START ii1 $seed" | Tee-Object "$run/status.log" -Append
    & 'D:\PDS_2025.2\PDS_2025.2-ads\bin\pds_shell.exe' -file "$src/build_v7.tcl" *> $log
    $code=$LASTEXITCODE
    if ($code -ne 0 -or !(Select-String -Quiet 'PDS v7 BUILD DONE' $log)){
        $failed++; "$(Get-Date -Format o) FAILED ii1 $seed rc=$code" | Tee-Object "$run/status.log" -Append;continue
    }
    $id=Split-Path $run -Leaf
    python -B -s "$PSScriptRoot/timing.py" $id $seed --save
    if($LASTEXITCODE){throw "Timing report incomplete"}
    $timing=Get-Content "$root/verification/board_test_kit/results_v9/timing/$($id)_s$seed.json" -Raw|ConvertFrom-Json
    if(!$timing.passed){$failed++}
    "$(Get-Date -Format o) DONE ii1 $seed passed=$($timing.passed) freq=$($timing.fmax_mhz)" | Tee-Object "$run/status.log" -Append
}
exit $failed
