@echo off
setlocal
pushd "%~dp0"
wsl.exe -d Ubuntu-20.04 -u jiao --cd "%CD%" --exec /bin/bash ./run_patrol.sh dynamic
set result=%ERRORLEVEL%
popd
echo SITL exit %result%
pause
exit /b %result%
