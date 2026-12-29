@echo off
setlocal
cd /d "%~dp0.."
".venv\Scripts\python.exe" scripts\race_fast.py %*
exit /b %errorlevel%
