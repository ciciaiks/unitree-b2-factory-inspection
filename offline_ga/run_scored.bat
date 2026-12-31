@echo off
cd /d "%~dp0"
python scored.py --roads "..\docs\lio_plant\transfers.csv"
if not errorlevel 1 start "" "output\scored_map\report.html"
pause
