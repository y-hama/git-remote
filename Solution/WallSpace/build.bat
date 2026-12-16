@echo off
setlocal
rem WallSpace ビルド: Visual Studio (C++ デスクトップ開発) が必要
cd /d "%~dp0"
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if not exist "%VSWHERE%" (echo vswhere が見つかりません。Visual Studio をインストールしてください。& exit /b 1)
for /f "usebackq delims=" %%i in (`"%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VSROOT=%%i"
if not defined VSROOT (echo C++ ビルドツールが見つかりません。& exit /b 1)
call "%VSROOT%\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
if not exist bin mkdir bin
if not exist obj mkdir obj
cl /nologo /O2 /EHsc /std:c++17 /W3 /DUNICODE /D_UNICODE /Fo:obj\ /Fe:bin\WallSpace.exe src\main.cpp src\effects.cpp src\space.cpp src\lenia.cpp src\ripple.cpp /link /SUBSYSTEM:WINDOWS user32.lib gdi32.lib || exit /b 1
echo ビルド成功: bin\WallSpace.exe
