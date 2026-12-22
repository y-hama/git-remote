@echo off
rem Build and start UniPhys, then open the browser.
rem Usage: run.bat [scene file] [-Cpu] [-NoBrowser]
setlocal
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\run.ps1" %*
set RESULT=%ERRORLEVEL%
if not "%RESULT%"=="0" pause
exit /b %RESULT%
