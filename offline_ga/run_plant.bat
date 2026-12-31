@echo off
cd /d "%~dp0"
python dynamic.py --plant
if not errorlevel 1 start "" "output\plant\report.html"
pause
