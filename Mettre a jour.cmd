@echo off
title Excavateur - mise a jour
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0Mettre a jour.ps1" %*
set "RESULT=%ERRORLEVEL%"
echo.
pause
exit /b %RESULT%
