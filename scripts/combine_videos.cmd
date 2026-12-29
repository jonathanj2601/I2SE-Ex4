@echo off
setlocal
cd /d "%~dp0.."
".venv\Scripts\python.exe" scripts\combine_videos.py %*
exit /b %errorlevel%
