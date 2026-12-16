@echo off
setlocal
rem Build WallSpace. Requires Visual Studio with the C++ desktop workload.
cd /d "%~dp0"
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if not exist "%VSWHERE%" (echo vswhere not found. Please install Visual Studio.& exit /b 1)
for /f "usebackq delims=" %%i in (`"%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VSROOT=%%i"
if not defined VSROOT (echo C++ build tools not found.& exit /b 1)
call "%VSROOT%\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
if not exist bin mkdir bin
if not exist obj mkdir obj
cl /nologo /O2 /EHsc /W3 /utf-8 /std:c++17 /DNOMINMAX /DUNICODE /D_UNICODE /Fo:obj\ /Fe:bin\WallSpace.exe ^
  src\main.cpp src\gfx.cpp src\gpu_effects.cpp src\gpu_space.cpp src\gpu_lenia.cpp ^
  src\effects.cpp src\space.cpp src\lenia.cpp src\ripple.cpp ^
  /link /SUBSYSTEM:WINDOWS user32.lib gdi32.lib d3d11.lib dxgi.lib d3dcompiler.lib || exit /b 1
rem Shaders are compiled at runtime, so copy them next to the exe.
if not exist bin\shaders mkdir bin\shaders
copy /y src\shaders\*.hlsl bin\shaders\ >nul
echo Build succeeded: bin\WallSpace.exe
