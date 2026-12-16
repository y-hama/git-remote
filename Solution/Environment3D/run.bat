@echo off
setlocal
chcp 65001 >nul
rem Environment3D 起動 (Windows ホストアプリ)。引数: --dev (Vite 開発サーバを開く) / --device cpu など
cd /d "%~dp0"
set EXE=src\backend\Env3D.App.Windows\bin\Release\net10.0-windows\Environment3D.exe
if not exist %EXE% call build.bat || (pause & exit /b 1)
if not exist src\frontend\dist\index.html call build.bat || (pause & exit /b 1)
start "" %EXE% %*
