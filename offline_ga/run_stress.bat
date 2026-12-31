@echo off
cd /d "%~dp0"
python dynamic.py --stress
if not errorlevel 1 start "" "output\stress\report.html"
pause
