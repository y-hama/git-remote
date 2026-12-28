@echo off
rem Build the whole solution (Release). It does not start MulDimen; use run.bat for that.
rem Option: build.bat nopause
setlocal
cd /d "%~dp0"
dotnet --list-sdks 2>nul | findstr /b /l /c:"10." >nul
if errorlevel 1 (
  echo ERROR: .NET 10 SDK is required. https://dotnet.microsoft.com/download
  set RESULT=1
  goto end
)
dotnet build MulDimen.slnx -c Release --nologo
set RESULT=%ERRORLEVEL%
if "%RESULT%"=="0" (
  echo Done. Start MulDimen with run.bat
) else (
  echo ERROR: Build failed. If MulDimen is running, close it and try again.
)
:end
if /i not "%~1"=="nopause" pause
exit /b %RESULT%
