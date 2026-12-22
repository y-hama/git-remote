@echo off
rem Build the whole solution (Release). Option: build.bat nopause
setlocal
cd /d "%~dp0"
where dotnet >nul 2>nul
if errorlevel 1 (
  echo ERROR: .NET 10 SDK is required. https://dotnet.microsoft.com/download
  set RESULT=1
  goto end
)
dotnet build UniPhys.slnx -c Release --nologo
set RESULT=%ERRORLEVEL%
:end
if /i not "%~1"=="nopause" pause
exit /b %RESULT%
