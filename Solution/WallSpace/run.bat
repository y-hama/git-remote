@echo off
cd /d "%~dp0"
rem Stop any running copy first (the app allows only one instance), then rebuild and start.
taskkill /im WallSpace.exe /f >nul 2>&1
call build.bat || exit /b 1
start "" /d bin bin\WallSpace.exe %*
