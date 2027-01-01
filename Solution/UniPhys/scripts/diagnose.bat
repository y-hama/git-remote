@echo off
rem Double-click: build UniPhys and report, for one scene, what takes time and when the GPU works (about 1-3 minutes).
rem Default scene: a water cone in the air. Or: diagnose.bat [scene file]
rem The NVIDIA kernel cache is turned off for this run only, so the first-run conversion time is measured.
setlocal
call "%~dp0..\build.bat" nopause
if errorlevel 1 goto end
set CUDA_CACHE_DISABLE=1
set SCENE=%~1
if "%SCENE%"=="" set SCENE=%~dp0..\scenes\mb-water-cone.uniphys.json
call "%~dp0..\run.bat" "%SCENE%" -Diagnose
:end
pause
