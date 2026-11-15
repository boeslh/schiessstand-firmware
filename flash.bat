@echo off
rem Doppelklick-Starter fuer flash.ps1 – kompiliert und ueberträgt die Firmware.
rem Ohne Argument wird der COM-Port des ESP32 automatisch gesucht.
rem Port fest vorgeben: flash.bat COM5

setlocal
set PORT=%~1

if "%PORT%"=="" (
    powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0flash.ps1"
) else (
    powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0flash.ps1" -Port %PORT%
)

echo.
pause
