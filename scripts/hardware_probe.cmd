@echo off
setlocal
cd /d "%~dp0.."
".venv\Scripts\python.exe" scripts\hardware_probe.py %*
exit /b %errorlevel%
