# Resolve every missing DDR3 IP helper module by running compile and copying
# the file the error names, until the compile is clean.
$ErrorActionPreference = 'Stop'
$IPDIR = 'D:\scpu_d1\vsrc\ddr3_ip'
$DEMO  = 'D:\紫光同创\盘古200Pro+开发板（MES2L676-200HP）配套资料\2_Demo\2_9_ddr3_test\2_9_ddr3_test\ddr3_test\ipcore\ddr3_test'
$GEN   = 'C:\Users\86187\Documents\deepseek-harness\default-workspace\tmp\gen_ddr3_probe.py'
$LOG   = 'D:\scpu_d1\ddr3_probe_iter.log'
$PDS   = 'D:\Pango\PDS_2025.2\PDS_2025.2-ads\bin\pds_shell.exe'

for ($i = 0; $i -lt 15; $i++) {
    & python $GEN | Out-Null
    Push-Location 'D:\scpu_d1'
    & $PDS -file pds/ddr3_probe.tcl 2>&1 | Tee-Object -FilePath $LOG | Out-Null
    Pop-Location
    $err = Select-String -Path $LOG -Pattern "referenced to undefined module" | Select-Object -First 1
    if (-not $err) {
        Write-Output "iter $i : compile clean"
        break
    }
    $src = ($err.Line -split ':')[1]
    $m = [regex]::Match($err.Line, "^\s*([A-Za-z_]\w*)\s+is referenced")
    # the module name is quoted at the start of the message
    $m2 = [regex]::Match($err.Line, "^E:.*?'([A-Za-z_]\w*)' is referenced")
    $mod = if ($m2.Success) { $m2.Groups[1].Value } else { ($err.Line -split "'")[1] }
    $f = Get-ChildItem $DEMO -Recurse -Filter "$mod.*" -ErrorAction SilentlyContinue |
         Where-Object { $_.Extension -eq '.v' -or $_.Extension -eq '.vp' } | Select-Object -First 1
    if (-not $f) { Write-Output "iter $i : $mod NOT FOUND in demo"; break }
    Copy-Item $f.FullName $IPDIR -Force
    Write-Output "iter $i : copied $($f.Name)"
}
Write-Output "=== staged files ==="
Get-ChildItem $IPDIR | Measure-Object | Select-Object -ExpandProperty Count
