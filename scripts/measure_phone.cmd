@echo off
setlocal
cd /d "%~dp0.."
".venv\Scripts\python.exe" scripts\measure_phone.py %*
exit /b %errorlevel%
