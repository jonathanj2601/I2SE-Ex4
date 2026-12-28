$ErrorActionPreference = 'Stop'
$projectPath = Split-Path -Parent $PSScriptRoot
Set-Location -LiteralPath $projectPath
$pythonPath = Join-Path $projectPath '.venv\Scripts\python.exe'
if (-not (Test-Path -LiteralPath $pythonPath)) { throw 'Project environment missing. See docs/INSTALLATION.md.' }
Write-Host 'CAMERA ONLY: no motor-control sender, no steering or throttle commands.'
Write-Host 'Connect WiFi manually only when you are ready. Close all other camera clients.'
$cameraSource = Read-Host 'RTSP URL (Enter uses starter candidate rtsp://172.16.11.1/live/ch00_1)'
if (-not $cameraSource) { $cameraSource = 'rtsp://172.16.11.1/live/ch00_1' }
$consentText = Read-Host 'Type PREVIEW to authorize this camera connection, or Enter to cancel'
if ($consentText -cne 'PREVIEW') { Write-Host 'Cancelled; no connection opened.'; exit 0 }
Write-Host 'Open http://127.0.0.1:8765 in your laptop browser. Press Ctrl+C to finish.'
& $pythonPath 'scripts\camera_diagnostic.py' '--source' $cameraSource '--allow-network' '--duration' '60'
exit $LASTEXITCODE
