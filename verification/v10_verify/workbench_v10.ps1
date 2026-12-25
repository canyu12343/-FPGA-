# Use the last hardware-qualified grid. Do not write the board, NIC or COM9.
param([switch]$Health,[switch]$Check,[switch]$Optical,[switch]$LegacyView,
      [ValidateRange(0,2)][int]$View=0,[ValidateRange(0,3600)][int]$Seconds=0)
$ErrorActionPreference='Stop'
[Console]::OutputEncoding=[Text.UTF8Encoding]::new($false)
$root=(Resolve-Path "$PSScriptRoot/../..").Path
if($Health -and !$Seconds){$Seconds=15}
if($Optical -and $LegacyView){throw 'Choose a single viewer'}
if($Optical -and $Health){throw 'A COM9 health check does not display a view'}
if(!(Test-Path -LiteralPath "$root/.sim_out/v10/active_grid_v10.json")){
    if($Optical){throw 'Missing verified nonmetric grid profile'}
    Write-Host 'OSC9 恒等网格接收器'
    if($Check){& pwsh.exe -NoProfile -File "$PSScriptRoot/preview.ps1" -Check}
    elseif($Health){& pwsh.exe -NoProfile -File "$PSScriptRoot/quick_health.ps1" -Seconds $Seconds}
    else{& pwsh.exe -NoProfile -File "$PSScriptRoot/preview.ps1" -Seconds $Seconds}
    exit $LASTEXITCODE
}
# Keep explicit -LegacyView for comparison. No switch or fall back on a failed check.
if(!$Health -and !$LegacyView -and $Seconds -le 600){$Optical=$true}
if(!$Check){
    $bound=[Net.NetworkInformation.IPGlobalProperties]::GetIPGlobalProperties().GetActiveUdpListeners()
    if($bound.Where({$_.Port -eq 52010}).Count){throw '请先退出其他 OSC9 窗口或占用 UDP 52010 的采集程序。'}
}
$vars=@('PYTHONPATH','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','OMP_NUM_THREADS')
$prior=@{}
foreach($k in $vars){$prior[$k]=[Environment]::GetEnvironmentVariable($k,'Process')}
Push-Location $root
try {
    $env:OPENBLAS_NUM_THREADS='1'
    $env:MKL_NUM_THREADS='1'
    $env:OMP_NUM_THREADS='1'
    $argvList=@('--seconds',[string]$Seconds)
    if($Check){$argvList+='--check'}
    elseif($Health){
        $argvList+='--health'
        Write-Host "用 COM9 和 UDP 交叉检查 $Seconds 秒。仅记录统计信息。"
    }else{
        $env:PYTHONPATH="$root/.sim_out/v10/osc9_gui"
        if(!(Test-Path -LiteralPath "$env:PYTHONPATH/cv2/__init__.py")){
            throw '请先准备本机显示组件 local_gui_v10.ps1 -Prepare -Check'
        }
    }
    if($Optical){
        if($Seconds -gt 600){throw 'Use up to 600 seconds for timed optical trials, or 0 for normal operation'}
        & python -s -B -X utf8 -u "$PSScriptRoot/optical_station_v10.py" --view $View @argvList
    }else{
        & python -s -B -X utf8 -u "$PSScriptRoot/active_receiver_v10.py" @argvList
    }
    $code=$LASTEXITCODE
    if($code -eq 2){Write-Warning '整链检查仍有未通过项，详见上面的本机记录。'}
    elseif($code){throw "实况接收失败 $code"}
    exit $code
}finally{
    foreach($k in $vars){[Environment]::SetEnvironmentVariable($k,$prior[$k],'Process')}
    Pop-Location
}
