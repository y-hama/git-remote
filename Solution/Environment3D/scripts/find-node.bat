@echo off
rem Make npm available. Usage: call scripts\find-node.bat
rem Uses npm on PATH if present; otherwise adds the Node.js bundled with Visual Studio to PATH.
where npm >nul 2>&1 && exit /b 0
set "_VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if exist "%_VSWHERE%" (
  for /f "usebackq delims=" %%i in (`"%_VSWHERE%" -all -prerelease -products * -property installationPath`) do (
    if exist "%%i\MSBuild\Microsoft\VisualStudio\NodeJs\npm.cmd" set "PATH=%%i\MSBuild\Microsoft\VisualStudio\NodeJs;%PATH%"
  )
)
set "_VSWHERE="
where npm >nul 2>&1 && exit /b 0
echo Node.js が見つかりません。https://nodejs.org/ から導入してください。
exit /b 1
