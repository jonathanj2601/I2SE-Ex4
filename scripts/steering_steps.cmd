@echo off
setlocal
cd /d "%~dp0.."
".venv\Scripts\python.exe" scripts\steering_steps.py %*
exit /b %errorlevel%
