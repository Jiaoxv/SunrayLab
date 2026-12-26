param([ValidateRange(1,65535)][int]$Port=$(if($env:LYON_PORT){$env:LYON_PORT}else{8830}),[switch]$NoBrowser,[string]$Db,[string]$Page='')
$ErrorActionPreference='Stop'
Set-Location -LiteralPath $PSScriptRoot
$py=$env:LYON_PYTHON
if(!$py){$py='D:\LyonCityTools\venv\Scripts\python.exe'}
if(!(Test-Path -LiteralPath $py)){$py='python'}
$probe=[Net.Sockets.TcpListener]::new([Net.IPAddress]::Loopback,$Port)
try {$probe.ExclusiveAddressUse=$true; $probe.Start()} catch {Write-Host "端口 $Port 不可用，请设置 LYON_PORT。";exit 2} finally {$probe.Stop()}
$url="http://127.0.0.1:$Port/"
$opts=@()
if($Db){$opts+=@('--db',$Db)}
Write-Host "LyonCity_V2 本地仿真 $url"
if(!$NoBrowser -and $env:LYON_NO_BROWSER -ne '1'){
 Start-Job -ArgumentList $url,$Page -ScriptBlock {
  param($u,$page)
  for($i=0;$i -lt 60;$i++){
   Start-Sleep 1
   try {$h=Invoke-RestMethod ($u+'api/v1/health') -TimeoutSec 2
    if($h.protocol_version -eq 1 -and $h.version -like 'LyonCity_V2*'){Start-Process ($u+$page);break}
   }catch{}
  }
 } | Out-Null
}
& $py 'ground_station\server.py' --host 127.0.0.1 --port $Port @opts
exit $LASTEXITCODE
