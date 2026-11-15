@echo off
rem Doppelklick-Starter fuer flash.ps1 -NoBuild – ueberträgt die zuletzt
rem kompilierte Firmware, OHNE neu zu kompilieren.
rem Ohne Argument wird der COM-Port des ESP32 automatisch gesucht.
rem Port fest vorgeben: flash_nobuild.bat COM5

setlocal
set PORT=%~1

if "%PORT%"=="" (
    powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0flash.ps1" -NoBuild
) else (
    powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0flash.ps1" -NoBuild -Port %PORT%
)

echo.
pause
