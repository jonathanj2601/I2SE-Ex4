@echo off
setlocal
cd /d "%~dp0.."
".venv\Scripts\python.exe" scripts\floor_measure.py %*
exit /b %errorlevel%
