@echo off
rem Double-click: build UniPhys, measure speed and GPU/CPU agreement, and open the report.
rem Default: representative scenes only (short). measure.bat all = every scene. Or: measure.bat [part of a scene name]
rem The default run must end within 10 minutes including the build, so note the start time.
setlocal
for /f %%t in ('powershell -NoProfile -Command "[DateTimeOffset]::UtcNow.ToUnixTimeSeconds()"') do set UNIPHYS_MEASURE_START=%%t
call "%~dp0..\build.bat" nopause
if errorlevel 1 goto end
call "%~dp0..\run.bat" -Measure %*
:end
pause
