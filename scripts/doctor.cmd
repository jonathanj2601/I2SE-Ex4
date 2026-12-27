@echo off
setlocal
cd /d "%~dp0.."
if not exist ".venv\Scripts\python.exe" (
  echo Project environment missing. See docs\INSTALLATION.md.
  exit /b 2
)
".venv\Scripts\python.exe" run.py doctor
exit /b %errorlevel%
