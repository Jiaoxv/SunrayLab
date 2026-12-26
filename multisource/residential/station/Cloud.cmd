@echo off
setlocal
pushd "%~dp0"
wsl.exe -d Ubuntu-20.04 -u jiao --cd "%CD%" --exec /bin/bash ./exploration_run.sh vertical chain cloud
set code=%ERRORLEVEL%
popd
pause
exit /b %code%
