@echo off
rem Double-click: build UniPhys, measure speed and GPU/CPU agreement, and open the report.
rem Default: representative scenes only (short). measure.bat all = every scene. Or: measure.bat [part of a scene name]
call "%~dp0..\build.bat" nopause
if errorlevel 1 goto end
call "%~dp0..\run.bat" -Measure %*
:end
pause
