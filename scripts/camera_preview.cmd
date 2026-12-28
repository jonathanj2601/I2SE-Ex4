@echo off
setlocal
powershell.exe -NoProfile -File "%~dp0camera_preview.ps1"
exit /b %errorlevel%
