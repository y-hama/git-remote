@echo off
setlocal
chcp 65001 >nul
rem Environment3D ビルド: Visual Studio (C++ デスクトップ開発) が必要
rem   build.bat          リリースビルド (/O2)
rem   build.bat debug    デバッグビルド (/Od /Zi)
cd /d "%~dp0"
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if not exist "%VSWHERE%" (echo vswhere が見つかりません。Visual Studio をインストールしてください。& exit /b 1)
for /f "usebackq delims=" %%i in (`"%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VSROOT=%%i"
if not defined VSROOT (echo C++ ビルドツールが見つかりません。& exit /b 1)
call "%VSROOT%\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1

if /i "%~1"=="debug" (
    set "CFLAGS=/Od /Zi /MDd /D_DEBUG /Fd:obj\Environment3D.pdb"
    set "LFLAGS=/DEBUG"
) else (
    set "CFLAGS=/O2 /MD /DNDEBUG"
    set "LFLAGS="
)

if not exist bin mkdir bin
if not exist obj mkdir obj
if exist obj\sources.rsp del obj\sources.rsp
for /r src %%f in (*.cpp) do echo "%%f">>obj\sources.rsp

cl /nologo /std:c++17 /utf-8 /EHsc /W4 /permissive- /MP %CFLAGS% /Isrc /Fo:obj\ /Fe:bin\Environment3D.exe @obj\sources.rsp /link %LFLAGS% || exit /b 1
echo ビルド成功: bin\Environment3D.exe
