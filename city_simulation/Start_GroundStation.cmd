@echo off
setlocal
chcp 936 >nul
cd /d "%~dp0"
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0Start_GroundStation.ps1" %*
if errorlevel 1 (
 if not "%LYON_NO_PAUSE%"=="1" pause
 exit /b 1
)
