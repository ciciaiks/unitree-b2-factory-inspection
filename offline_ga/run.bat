@echo off
cd /d "%~dp0"
python dynamic.py
if not errorlevel 1 start "" "output\dynamic\report.html"
pause
