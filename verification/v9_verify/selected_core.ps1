# Read-only acceptance of the selected core. Does not run synthesis or modify evidence.
[CmdletBinding()]
param()
$ErrorActionPreference = 'Stop'
$root = (Get-Item -LiteralPath "$PSScriptRoot/../..").FullName
$first = '20261220_120744_850'
$confirmed = '20261220_183008_151'
$held = '20261220_144214_180'
$frames = 'A3_20261220_120744_378'
$simulation = Join-Path $root ".sim_out/pds_v9"
$receipts = Join-Path $root "verification/board_test_kit/results_v9"
$expected = 'fanout_guide=32 cache=1 grid_guard=True local_curve=True ii1_period_ps=9500'
$match = "$first $frames"
$canonical = @{}
foreach ($id in @($first,$confirmed,$held)) {
    $d = Join-Path $simulation $id
    $src = (Get-Item -LiteralPath "$d/src").FullName
    if ((Get-Content -LiteralPath "$d/strategy.txt" -Raw).Trim() -cne $expected) {throw "Different strategy $id"}
    if ($id -ne $first -and (Get-Content -LiteralPath "$d/replicated_from.txt" -Raw).Trim() -cne $match) {throw "Different replay $id"}
    $hashes = @(Import-Csv -LiteralPath "$d/sources.csv")
    if ($hashes.Count -ne 97 -or @(Get-ChildItem -LiteralPath $src -Recurse -File -Force).Count -ne 97) {throw 'Snapshot count'}
    $seen=@{}
    foreach ($entry in $hashes) {
        $path = (Resolve-Path -LiteralPath $entry.Path).ProviderPath
        if (!$path.StartsWith($src+'\',[StringComparison]::OrdinalIgnoreCase) -or $entry.Algorithm -cne 'SHA256') {throw 'Manifest path'}
        $name = $path.Substring($src.Length+1)
        if ($seen.ContainsKey($name)) {throw 'Duplicate entry'}
        $seen[$name]=$true
        $digest = (Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash
        if ($digest -cne $entry.Hash) {throw "Modified input $id $name"}
        if ($name -ceq 'build_v7.tcl') {
            # Only the source root in the command script can vary between snapshots.
            $code = [IO.File]::ReadAllText($path)
            $folder = $src.Replace('\','/')
            if (!$code.Contains($folder)) {throw 'Missing absolute source path'}
            $digest = $code.Replace($folder,'@PDS_SNAPSHOT_ROOT@')
        }
        if ($id -ceq $first) {$canonical[$name]=$digest}
        elseif (!$canonical.ContainsKey($name) -or $canonical[$name] -cne $digest) {throw "Different input $id $name"}
    }
    $archive = Get-Content -LiteralPath "$receipts/$frames/vs_v8_$id.json" -Raw | ConvertFrom-Json
    $decoded = & python -B -s -X utf8 "$PSScriptRoot/compare_frames.py" $frames $id
    if ($LASTEXITCODE) {throw 'A3 compare'}
    $regenerated=($decoded -join [Environment]::NewLine) | ConvertFrom-Json
    if (($regenerated | ConvertTo-Json -Depth 16 -Compress) -cne ($archive | ConvertTo-Json -Depth 16 -Compress) -or
        !$archive.crc_equal -or !$archive.counters_equal -or $archive.frames -ne 30 -or $archive.cycles -ne 942167) {throw 'A3 mismatch'}
    if ($id -ceq $held) {
        if (!(Select-String -LiteralPath "$d/status.log" -Quiet -Pattern 'DEFERRED before PDS start') -or
            @(Get-ChildItem -LiteralPath $d -Filter '*.rtr' -Recurse -File).Count -ne 0 -or
            @(Get-ChildItem -LiteralPath "$receipts/timing" -Filter "$($id)_s*.json" -File).Count -ne 0) {throw 'Deferred run status'}
        Write-Output "$id deferred duplicate. No frequency attributed."
    }
}
foreach ($seed in 1..3) {
    $id = if ($seed -eq 1) {$first} else {$confirmed}
    $d=Join-Path $simulation $id
    $target=Join-Path $d "720p96_ii1_v7_s$($seed)_9p500ns/prj_tasks"
    $status=Get-Content -LiteralPath "$receipts/timing/$($id)_s$seed.json" -Raw | ConvertFrom-Json
    if (!$status.passed -or $status.seed -ne $seed -or $status.period_ns -ne 9.5 -or $status.project -cne $d -or
        $status.fmax_mhz -le 105. -or $status.util.lutm -ne 0 -or !$status.no_adm4096) {throw "Run mismatch $id $seed"}
    $reports=@("$target/syn_1/synthesize/v6_top_inst.snr","$target/pnr_1/place_route/v6_top_inst.ror",
               "$target/pnr_1/report_timing/v6_top_inst.rtr","$d/ii1-$seed.log")
    foreach ($file in $reports) {
        $name=Split-Path -Leaf $file
        if ((Get-FileHash -LiteralPath $file -Algorithm SHA256).Hash -ine $status.evidence.$name) {throw "Report changed $name"}
    }
    foreach ($corner in 'Slow','Fast') {
        foreach ($kind in 'Setup','Hold','Minimum Pulse Width') {
            $gate=$status.checks."$corner $kind"
            if (!$gate -or $gate.violations -ne 0 -or $gate.total_slack -ne 0 -or $gate.endpoints -le 0 -or $gate.slack -lt 0) {throw "Timing error $seed"}
        }
    }
    $routed = & python -B -s -X utf8 "$PSScriptRoot/timing.py" $id $seed
    if ($LASTEXITCODE -or !($routed -like "True $($status.fmax_mhz) *")) {throw "Cannot reproduce $seed"}
    Write-Output "Seed $seed $id $($status.fmax_mhz) MHz"
}
Write-Output "PASS selected core, 3 routed seeds, 18 timing checks, 30 frames, 96 identical files plus path-only Tcl per snapshot"

