@echo off
setlocal
chcp 65001 >nul
rem Environment3D 起動 (引数はそのまま exe に渡す)
cd /d "%~dp0"
call build.bat || (pause & exit /b 1)
bin\Environment3D.exe %*
pause
