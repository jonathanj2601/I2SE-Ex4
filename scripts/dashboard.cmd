@echo off
setlocal
cd /d "%~dp0.."
".venv\Scripts\python.exe" scripts\dashboard.py %*
exit /b %errorlevel%
