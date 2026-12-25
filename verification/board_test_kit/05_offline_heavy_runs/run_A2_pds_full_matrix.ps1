param(
    [string[]]$OnlyJobs = @()
)

# =============================================================================
# A2: PDS 2025.2 10 组全流程硅片矩阵 (完全保留 .sim_out 所有产物不删除!)
#   1-3 : 720p96_full_v6  seed=1/2/3 @ 9.500ns  (三随机种子 >105 MHz 铁证)
#   4-5 : 720p96_full_v6  seed=1/2   @ 9.090ns  (110.01 MHz 频率上限冲刺)
#   6   : 720p96_full_v6  seed=2     @ 8.700ns  (114.94 MHz 硅片极限摸底)
#   7-8 : 720p96_ii1_v6   seed=1/2   @ 10.000ns (独立 II=1 100MHz 真 720p60 冲刺)
#   9   : 720p96_ii1_v6   seed=2     @ 9.500ns  (独立 II=1 105MHz 冲刺)
#   10  : 720p96_board_v6 seed=2     @ 9.500ns  (板级外设顶层全流程)
# =============================================================================
$ErrorActionPreference = "Continue"
$pdsShell = "D:\PDS_2025.2\PDS_2025.2-ads\bin\pds_shell.exe"
$buildTcl = "D:\FPGA\hardware\pds_championship\build_v6.tcl"
$outRoot  = "D:/FPGA/.sim_out/pds_v61"
$resDir   = "D:\FPGA\verification\board_test_kit\results\A2_pds_matrix"
New-Item -ItemType Directory -Force -Path $resDir | Out-Null
$csvPath  = Join-Path $resDir "pds_matrix_summary.csv"

if (-not (Test-Path $csvPath)) {
    "Job,Mode,Tag,Seed,ClkNs,RC,ElapsedMin,Adm4096,EstFmaxMHz,SlowWNS,SlowTNS,FastWHS,LUT,LUTM,FF,DRM_Grid,APM" | Out-File -FilePath $csvPath -Encoding utf8
}

$jobs = @(
    @{ Name="01_full_s1_9p5ns";   Mode="720p96_full_v6";  Tag="v61"; Seed="1"; Clk="9.500"  },
    @{ Name="02_full_s2_9p5ns";   Mode="720p96_full_v6";  Tag="v61"; Seed="2"; Clk="9.500"  },
    @{ Name="03_full_s3_9p5ns";   Mode="720p96_full_v6";  Tag="v61"; Seed="3"; Clk="9.500"  },
    @{ Name="04_full_s1_9p09ns";  Mode="720p96_full_v6";  Tag="v61"; Seed="1"; Clk="9.090"  },
    @{ Name="05_full_s2_9p09ns";  Mode="720p96_full_v6";  Tag="v61"; Seed="2"; Clk="9.090"  },
    @{ Name="06_full_s2_8p70ns";  Mode="720p96_full_v6";  Tag="v61"; Seed="2"; Clk="8.700"  },
    @{ Name="07_ii1_s1_10p0ns";   Mode="720p96_ii1_v6";   Tag="v61"; Seed="1"; Clk="10.000" },
    @{ Name="08_ii1_s2_10p0ns";   Mode="720p96_ii1_v6";   Tag="v61"; Seed="2"; Clk="10.000" },
    @{ Name="09_ii1_s2_9p5ns";    Mode="720p96_ii1_v6";   Tag="v61"; Seed="2"; Clk="9.500"  },
    @{ Name="10_board_s2_9p5ns";  Mode="720p96_board_v6"; Tag="v61"; Seed="2"; Clk="9.500"  }
)

$fail = 0
foreach ($j in $jobs) {
    if ($OnlyJobs.Count -gt 0 -and ($OnlyJobs -notcontains $j.Name)) { continue }
    $clkTag = $j.Clk.Replace(".", "p")
    $runDir = "D:\FPGA\.sim_out\pds_v61\$($j.Mode)_$($j.Tag)_s$($j.Seed)_${clkTag}ns"
    $dstDir = Join-Path $resDir "$($j.Name)"
    New-Item -ItemType Directory -Force -Path $runDir, $dstDir | Out-Null

    Write-Host "`n================================================================" -ForegroundColor Cyan
    Write-Host "[A2-PDS] START $($j.Name): mode=$($j.Mode) seed=$($j.Seed) clk=$($j.Clk)ns  ($(Get-Date -Format 'yyyy-MM-dd HH:mm:ss'))" -ForegroundColor Cyan
    Write-Host "================================================================" -ForegroundColor Cyan

    $env:V6_MODE     = $j.Mode
    $env:V6_TAG      = $j.Tag
    $env:V6_SEED     = $j.Seed
    $env:V6_CLOCK_NS = $j.Clk
    $env:V6_SYN_ONLY = "0"
    $env:V6_OUT_ROOT = $outRoot

    $t0 = Get-Date
    Push-Location D:\FPGA
    & $pdsShell -file $buildTcl *>&1 | Tee-Object -FilePath "$runDir\pds_stdout.log" | Out-Null
    $rc = $LASTEXITCODE
    Pop-Location
    $mins = [math]::Round(((Get-Date) - $t0).TotalMinutes, 1)

    $adm = 0
    if (Test-Path "$runDir\pds_stdout.log") {
        $adm = (Select-String -Path "$runDir\pds_stdout.log" -Pattern "Adm-4096").Count
    }
    $snr = Get-ChildItem -Path $runDir -Recurse -Filter "*.snr" -ErrorAction SilentlyContinue | Select-Object -First 1
    $ror = Get-ChildItem -Path $runDir -Recurse -Filter "*.ror" -ErrorAction SilentlyContinue | Select-Object -First 1
    $rtr = Get-ChildItem -Path $runDir -Recurse -Filter "*.rtr" -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($snr) { Copy-Item -Force $snr.FullName $dstDir }
    if ($ror) { Copy-Item -Force $ror.FullName $dstDir }
    if ($rtr) { Copy-Item -Force $rtr.FullName $dstDir }

    $fmax = "NA"; $wns = "NA"; $tns = "NA"; $whs = "NA"
    $lut = "NA"; $lutm = "NA"; $ff = "NA"; $drm = "NA"; $apm = "NA"
    if ($rtr) {
        $txt = Get-Content $rtr.FullName -Raw
        if ($txt -match "clk_core\s+[\d\.]+\s+MHz\s+([\d\.]+)\s+MHz") { $fmax = $Matches[1] }
        if ($txt -match "Setup Summary\(Slow Corner\)[\s\S]*?clk_core\s+clk_core\s+([-\d\.]+)\s+([-\d\.]+)") { $wns = $Matches[1]; $tns = $Matches[2] }
        if ($txt -match "Hold Summary\(Fast Corner\)[\s\S]*?clk_core\s+clk_core\s+([-\d\.]+)") { $whs = $Matches[1] }
    }
    if ($ror) {
        $rtxt = Get-Content $ror.FullName -Raw
        if ($rtxt -match "\|\s*v6_top_inst\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*([\d\.]+)") {
            $lut = $Matches[1]; $ff = $Matches[2]; $lutm = $Matches[3]; $apm = $Matches[4]
        }
        if ($rtxt -match "\|\s*DRM\(grid\)\s*\|\s*(\d+)\s*\|") { $drm = $Matches[1] }
    }

    $line = "$($j.Name),$($j.Mode),$($j.Tag),$($j.Seed),$($j.Clk),$rc,$mins,$adm,$fmax,$wns,$tns,$whs,$lut,$lutm,$ff,$drm,$apm"
    $line | Out-File -FilePath $csvPath -Append -Encoding utf8
    Write-Host "[A2-PDS] DONE $($j.Name): rc=$rc (${mins}min) Fmax=${fmax}MHz WNS=${wns}ns WHS=${whs}ns LUT=$lut DRM=$drm APM=$apm Adm4096=$adm" -ForegroundColor Green
    if ($rc -ne 0) { $fail++ }
}

Write-Host "`n[A2-PDS] 10 组全流程矩阵完成！汇总表: $csvPath" -ForegroundColor Green
Get-Content $csvPath
exit $fail
