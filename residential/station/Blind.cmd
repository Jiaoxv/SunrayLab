@echo off
setlocal
pushd "%~dp0"
wsl.exe -d Ubuntu-20.04 -u jiao --cd "%CD%" --exec /bin/bash ./blind_run.sh house_3 710
set code=%ERRORLEVEL%
popd
pause
exit /b %code%
