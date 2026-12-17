param(
    [switch]$DryRun
)

$root = "D:\FPGA\.sim_out"
if (-not (Test-Path $root)) {
    Write-Host ".sim_out 不存在，无需清理。" -ForegroundColor Green
    exit 0
}

$beforeMB = [math]::Round(((Get-ChildItem -Path $root -Recurse -File -ErrorAction SilentlyContinue | Measure-Object Length -Sum).Sum) / 1MB, 1)
Write-Host "=== 清理前 .sim_out 总占用: $beforeMB MB ===" -ForegroundColor Yellow

# 只清理体积巨大且可完全重新生成的编译/布局中间二进制文件
# 严格保留 100% 所有可读报告与证据 (.snr/.ror/.rtr/.log/.sbit/.json/.csv/.png/.txt/.npy)
$targets = Get-ChildItem -Path $root -Recurse -File -Include *.vm,*.netlist,*.db,*.adf,*.vvp -ErrorAction SilentlyContinue
$reclaimMB = [math]::Round((($targets | Measure-Object Length -Sum).Sum) / 1MB, 1)
Write-Host "可安全释放的 PDS/仿真中间二进制文件: $($targets.Count) 个，共 $reclaimMB MB" -ForegroundColor Cyan
Write-Host "（所有 .snr/.ror/.rtr/.log/.sbit/.json/.csv/.png 证据文件 100% 原样保留！）" -ForegroundColor DarkGray

if ($DryRun) {
    Write-Host "[DryRun] 仅预览未删除。如需执行清理，去掉 -DryRun 运行即可。" -ForegroundColor Yellow
    exit 0
}

$targets | Remove-Item -Force -ErrorAction SilentlyContinue
$afterMB = [math]::Round(((Get-ChildItem -Path $root -Recurse -File -ErrorAction SilentlyContinue | Measure-Object Length -Sum).Sum) / 1MB, 1)
Write-Host "=== 清理完成！.sim_out 从 $beforeMB MB 瘦身至 $afterMB MB（已释放 $([math]::Round($beforeMB - $afterMB, 1)) MB）===" -ForegroundColor Green
