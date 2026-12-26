@echo off
chcp 936 >nul
setlocal
cd /d "%~dp0"
set "PY=D:\LyonCityTools\venv\Scripts\python.exe"
if not exist "%PY%" set "PY=python"
echo 运行 LyonCity 全部测试（静态数据 / API+WebSocket / headless Chrome 界面）...
"%PY%" tests\run_all.py
set "RC=%ERRORLEVEL%"
if not "%LYON_NO_PAUSE%"=="1" pause
exit /b %RC%
