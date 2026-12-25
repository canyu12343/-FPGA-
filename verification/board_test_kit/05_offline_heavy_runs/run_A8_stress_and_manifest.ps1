$ErrorActionPreference = "Continue"
$resRoot = "D:\FPGA\verification\board_test_kit\results"
$a8Dir   = Join-Path $resRoot "A8_manifest_and_integrity"
New-Item -ItemType Directory -Force -Path $a8Dir | Out-Null

Write-Host "[A8] 1/2 校验 D:\FPGA\01_code 全部 615 文件 SHA-256 完整性..." -ForegroundColor Cyan
$c01Files = Get-ChildItem -Path "D:\FPGA\01_code" -Recurse -File | Sort-Object FullName
$c01Map = @{}
foreach ($f in $c01Files) {
    $rel = $f.FullName.Substring(16).Replace("\", "/")
    $c01Map[$rel] = (Get-FileHash -Path $f.FullName -Algorithm SHA256).Hash.ToLower()
}

Write-Host "[A8] 2/2 汇总 verification\board_test_kit\results 全部产物 SHA-256 清单..." -ForegroundColor Cyan
$resFiles = Get-ChildItem -Path $resRoot -Recurse -File | Where-Object { $_.Name -ne "RESULTS_MANIFEST.json" } | Sort-Object FullName
$resList = @()
foreach ($f in $resFiles) {
    $resList += [PSCustomObject]@{
        rel_path = $f.FullName.Substring($resRoot.Length + 1).Replace("\", "/")
        bytes    = $f.Length
        sha256   = (Get-FileHash -Path $f.FullName -Algorithm SHA256).Hash.ToLower()
        mtime    = $f.LastWriteTime.ToString("yyyy-MM-dd HH:mm:ss")
    }
}

$manifest = [PSCustomObject]@{
    generated_at    = (Get-Date).ToString("yyyy-MM-ddTHH:mm:ssK")
    code01_count    = $c01Files.Count
    code01_sha256   = $c01Map
    result_count    = $resList.Count
    result_files    = $resList
}
$mPath = Join-Path $a8Dir "RESULTS_MANIFEST.json"
$manifest | ConvertTo-Json -Depth 5 | Out-File -FilePath $mPath -Encoding utf8
Write-Host "[A8 DONE] 01_code=$($c01Files.Count) files | results=$($resList.Count) files | Manifest=$mPath" -ForegroundColor Green
exit 0
