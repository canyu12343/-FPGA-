# Receiver for an explicitly qualified nonmetric vertical grid. No programmer or writes to COM9.
param([ValidatePattern('^camera_\d{8}_\d{6}_\d{6}_s[123]$')][string]$Run,
      [switch]$Headless,[switch]$Optics,[switch]$Com9,[switch]$Check,
      [ValidateRange(0,3600)][int]$Seconds=0)
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$vars=@('PYTHONPATH','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','OMP_NUM_THREADS')
$orig=@{}
foreach($k in $vars){$orig[$k]=[Environment]::GetEnvironmentVariable($k,'Process')}
Push-Location $root
try {
    $env:OPENBLAS_NUM_THREADS='1'
    $env:MKL_NUM_THREADS='1'
    $env:OMP_NUM_THREADS='1'
    if(!$Headless){
        $env:PYTHONPATH="$root/.sim_out/v10/osc9_gui"
        if(!(Test-Path -LiteralPath "$env:PYTHONPATH/cv2/__init__.py")){
            throw 'First prepare the local GUI via local_gui_v10.ps1 -Prepare -Check'
        }
    }
    if($Check){
        & python -s -B -X utf8 "$PSScriptRoot/test_row_input.py"
        if($LASTEXITCODE){throw 'Row input test failed'}
        & python -s -B -X utf8 "$PSScriptRoot/test_row_panel.py"
        if($LASTEXITCODE){throw 'Row panel test failed'}
        exit 0
    }
    if(!$Run){
        $file="$root/.sim_out/v10/active_grid_v10.json"
        if(!(Test-Path -LiteralPath $file)){throw '未启用实测行校正配置。'}
        $row=Get-Content -LiteralPath $file -Raw|ConvertFrom-Json
        if($row.mode -ne 'row_diagnostic' -or $row.metric -ne $false -or
           $row.run -notmatch '^camera_\d{8}_\d{6}_\d{6}_s[123]$'){throw 'Invalid row profile'}
        $Run=$row.run
    }
    if(($Headless -and !$Seconds) -or ($Optics -and !$Headless) -or
       ($Com9 -and (!$Headless -or $Seconds -gt 300))){throw 'For optical or serial checks use -Headless and a finite interval'}
    $bound=[Net.NetworkInformation.IPGlobalProperties]::GetIPGlobalProperties().GetActiveUdpListeners()
    if($bound.Where({$_.Port -eq 52010}).Count){throw '请先关闭其他 OSC9 窗口或采集程序。'}
    $opts=@('--image',$Run,'--seconds',[string]$Seconds)
    if(!$Headless){$opts+='--gui'}
    if($Optics){$opts+='--optics'}
    if($Com9){
        $c=@(Get-CimInstance Win32_SerialPort -Filter "DeviceID='COM9'"|Where-Object {$_.PNPDeviceID -match '^USB\\VID_10C4&PID_EA60\\'})
        if($c.Count -ne 1){throw '未识别到匹配的 COM9 设备。'}
        $opts+='--com9'
    }
    Write-Host "OSC9   /   PG200   /   $Run"
    Write-Host '仅限临时行校正诊断。禁用距离和尺寸，按 1–5 切换视图，R 切换原图和校正，Esc 退出。'
    & python -s -B -X utf8 -u "$PSScriptRoot/row_station.py" @opts
    $code=$LASTEXITCODE
    if($code -eq 2){Write-Warning '整链检查仍有未通过项，见本机 summary.json。'}
    elseif($code){throw "行校正接收器错误 $code"}
    exit $code
} finally {
    foreach($k in $vars){[Environment]::SetEnvironmentVariable($k,$orig[$k],'Process')}
    Pop-Location
}
