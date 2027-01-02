@echo off
rem Double-click: build UniPhys and report what takes time and when the GPU works, then run mb-water-spill to 1.4 s (a few minutes, at most about 15).
rem Default scene: water spilling off a table. Or: diagnose.bat [scene file]
rem The NVIDIA kernel cache is turned off for this run only, so the first-run conversion time is measured.
setlocal
call "%~dp0..\build.bat" nopause
if errorlevel 1 goto end
set CUDA_CACHE_DISABLE=1
set SCENE=%~1
if "%SCENE%"=="" set SCENE=%~dp0..\scenes\mb-water-spill.uniphys.json
call "%~dp0..\run.bat" "%SCENE%" -Diagnose
:end
pause
