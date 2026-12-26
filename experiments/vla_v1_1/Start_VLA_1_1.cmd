@echo off
setlocal
cd /d "%~dp0"
python -B -X utf8 observer.py
if errorlevel 1 pause
