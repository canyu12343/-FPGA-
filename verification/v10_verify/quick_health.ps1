# Live-only OSC9 checker. Does not start a programmer or change adapter settings.
param([ValidateRange(6,120)][int]$Seconds=15,[switch]$UdpOnly,[switch]$Test)
$ErrorActionPreference='Stop'
[Console]::OutputEncoding=[Text.UTF8Encoding]::new($false)
$root=(Resolve-Path "$PSScriptRoot/../..").Path
$cmd=@('-s','-B','-X','utf8','-u',"$PSScriptRoot/quick_health.py")
if($Test){& python @cmd --test;exit $LASTEXITCODE}
$bound=[Net.NetworkInformation.IPGlobalProperties]::GetIPGlobalProperties().GetActiveUdpListeners()
if($bound.Where({$_.Port -eq 52010}).Count){throw '请先关闭 OSC9 实时窗口和占用 UDP 52010 的采集程序。'}
$dev=@(Get-NetAdapter -Physical|Where-Object {$_.Status -eq 'Up' -and $_.FullDuplex -and $_.LinkSpeed -eq '1 Gbps' -and
    (Get-NetIPAddress -InterfaceIndex $_.InterfaceIndex -AddressFamily IPv4 -ErrorAction SilentlyContinue).IPAddress -contains '192.168.137.1'})
if($dev.Count -ne 1 -or (Get-NetRoute -InterfaceIndex $dev[0].InterfaceIndex -DestinationPrefix '0.0.0.0/0' -ErrorAction SilentlyContinue)){
    throw '未确认 FPGA 专用千兆直连网口，未更改配置。'
}
$cmd+=@('--seconds',[string]$Seconds)
if(!$UdpOnly){
    $port=@(Get-CimInstance Win32_SerialPort -Filter "DeviceID='COM9'" | Where-Object {$_.PNPDeviceID -match '^USB\\VID_10C4&PID_EA60\\'})
    if($port.Count -eq 1){$cmd+='--com9'}
    else{Write-Warning '未识别到匹配的 COM9，仅记录网口统计，曝光状态将显示未确认。'}
}
Write-Host "正在连续检查 $Seconds 秒。只保存数值，不存图，不写设备。"
& python @cmd
exit $LASTEXITCODE
