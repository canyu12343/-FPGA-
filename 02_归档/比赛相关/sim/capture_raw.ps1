param(
    [int]$Seconds = 10,
    [string]$PortName = 'COM14',
    [string]$OutFile = 'uart_raw.bin'
)
$ErrorActionPreference = 'Stop'
$p = New-Object System.IO.Ports.SerialPort $PortName, 115200, 'None', 8, 'One'
$p.ReadTimeout = 500
$p.Open()
$ms = New-Object System.IO.MemoryStream
$end = (Get-Date).AddSeconds($Seconds)
while ((Get-Date) -lt $end) {
    try {
        $b = $p.ReadByte()
        if ($b -ge 0) { $ms.WriteByte([byte]$b) }
    } catch { }
}
$p.Close()
$bytes = $ms.ToArray()
[System.IO.File]::WriteAllBytes($OutFile, $bytes)
Write-Output "=== captured $($bytes.Length) bytes"
if ($bytes.Length -gt 0) {
    $hex = ($bytes[0..([Math]::Min(63,$bytes.Length-1))] | ForEach-Object { $_.ToString('X2') }) -join ' '
    Write-Output $hex
    $txt = [System.Text.Encoding]::ASCII.GetString($bytes)
    Write-Output $txt
}
