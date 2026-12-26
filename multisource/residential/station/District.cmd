@echo off
setlocal
pushd "%~dp0"
echo Live monitor at http://127.0.0.1:8815/
wsl.exe -d Ubuntu-20.04 -u jiao --cd "%CD%" --exec /bin/bash ./station.sh all
set code=%ERRORLEVEL%
popd
echo Survey exit %code%
pause
exit /b %code%
