@echo off
setlocal
pushd "%~dp0"
wsl.exe -d Ubuntu-20.04 -u jiao --cd "%CD%" --exec /bin/bash ./connect.sh
set result=%ERRORLEVEL%
popd
echo Finished: %result%
pause

exit /b %result%
