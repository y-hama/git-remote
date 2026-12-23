@echo off
rem Start UniPhys and open its window. It does not build; use build.bat for that.
rem Usage: run.bat [scene file] [-Cpu] [-NoBrowser]
setlocal
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\run.ps1" %*
set RESULT=%ERRORLEVEL%
if not "%RESULT%"=="0" pause
exit /b %RESULT%
