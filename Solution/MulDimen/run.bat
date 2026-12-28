@echo off
rem Start MulDimen and open its window. It does not build; use build.bat for that.
rem Usage: run.bat [demo file] [-Cpu] [-NoBrowser]
setlocal
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\run.ps1" %*
set RESULT=%ERRORLEVEL%
if not "%RESULT%"=="0" pause
exit /b %RESULT%
