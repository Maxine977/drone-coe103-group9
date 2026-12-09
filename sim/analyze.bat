@echo off
rem One-click analysis: read output.csv, print scores, open report.html
cd /d "%~dp0"
python analyze.py %*
if errorlevel 1 (
    echo Analysis FAILED
    pause
    exit /b 1
)
start "" report.html
pause
