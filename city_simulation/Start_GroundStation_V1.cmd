@echo off
chcp 936 >nul
setlocal
cd /d "%~dp0"
set "PORT=8830"
if not "%LYON_PORT%"=="" set "PORT=%LYON_PORT%"
set "PY=D:\LyonCityTools\venv\Scripts\python.exe"
if not exist "%PY%" set "PY=python"
echo ============================================================
echo  LyonCity 数字孪生地面站（本地模拟，非实飞）
echo  目录: %CD%
echo  Python: %PY%
echo  地址: http://127.0.0.1:%PORT%/
echo  关闭本窗口或按 Ctrl+C 即停止服务。
echo ============================================================
if not "%LYON_NO_BROWSER%"=="1" start "" /min powershell -NoProfile -WindowStyle Hidden -Command "Start-Sleep -Seconds 3; Start-Process 'http://127.0.0.1:%PORT%/'"
"%PY%" digital_twin\station_server.py --port %PORT%
if errorlevel 1 (
  echo.
  echo [错误] 服务启动失败。请检查依赖: "%PY%" -m pip install -r requirements.txt
  if not "%LYON_NO_PAUSE%"=="1" pause
  exit /b 1
)
endlocal
