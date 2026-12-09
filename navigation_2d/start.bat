@echo off
setlocal
cd /d "%~dp0"
python demo.py %*
if errorlevel 1 exit /b 1
