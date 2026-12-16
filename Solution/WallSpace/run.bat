@echo off
cd /d "%~dp0"
if not exist bin\WallSpace.exe call build.bat || exit /b 1
start "" bin\WallSpace.exe %*
