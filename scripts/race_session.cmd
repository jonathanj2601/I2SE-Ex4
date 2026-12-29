@echo off
setlocal
cd /d "%~dp0.."
".venv\Scripts\python.exe" scripts\race_session.py %*
exit /b %errorlevel%
