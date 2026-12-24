@echo off
rem Start UniPhys and open its window. It does not build; use build.bat for that.
rem Usage: run.bat [scene file] [-Cpu] [-NoBrowser]
rem Measure the speed of the demos: run.bat -Speed [part of a scene name] [-Cpu]
rem Measure many copies of a demo at once: run.bat -Many [part of a scene name] [-Cpu]
setlocal
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\run.ps1" %*
set RESULT=%ERRORLEVEL%
if not "%RESULT%"=="0" pause
exit /b %RESULT%
