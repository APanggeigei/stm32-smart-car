@echo off
setlocal
set "PORT=%~1"
if not defined PORT set "PORT=COM18"
python "%~dp0tools\ground_station_gui.py" --local --port "%PORT%" --record
if errorlevel 1 pause
