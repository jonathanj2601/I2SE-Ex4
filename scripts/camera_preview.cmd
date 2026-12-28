@echo off
setlocal
cd /d "%~dp0.."
if not exist ".venv\Scripts\python.exe" (
  echo Project environment missing. See docs\INSTALLATION.md.
  exit /b 2
)
".venv\Scripts\python.exe" "%~dp0camera_preview.py" %*
exit /b %errorlevel%
