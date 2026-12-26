# LyonCity 数字孪生地面站启动脚本（PowerShell，本地模拟，非实飞）
# 用法：
#   powershell -NoProfile -ExecutionPolicy Bypass -File .\Start_GroundStation.ps1
#   powershell -NoProfile -ExecutionPolicy Bypass -File .\Start_GroundStation.ps1 -Port 8830 -NoBrowser
param(
    [int]$Port = 8830,
    [switch]$NoBrowser
)
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot
$py = 'D:\LyonCityTools\venv\Scripts\python.exe'
if (-not (Test-Path -LiteralPath $py)) { $py = 'python' }
Write-Host "LyonCity 数字孪生地面站: http://127.0.0.1:$Port/  (python: $py)"
Write-Host "关闭窗口或 Ctrl+C 即停止服务。"
if (-not $NoBrowser) {
    Start-Job -ScriptBlock {
        param($p)
        Start-Sleep -Seconds 3
        Start-Process "http://127.0.0.1:$p/"
    } -ArgumentList $Port | Out-Null
}
& $py 'digital_twin\station_server.py' --port $Port
