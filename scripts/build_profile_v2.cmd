@echo off
setlocal
cd /d "%~dp0.."
".venv\Scripts\python.exe" scripts\build_profile_v2.py %*
exit /b %errorlevel%
