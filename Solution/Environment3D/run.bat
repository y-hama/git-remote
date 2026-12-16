@echo off
setlocal
chcp 65001 >nul
rem Environment3D 起動
rem   S01 時点: ヘッドレスホストを起動し、既定のブラウザで画面を開く
rem   S02-T01 以降: Windows ホストアプリを起動する (このファイルを更新する)
cd /d "%~dp0"
if not exist src\backend\Env3D.Host.Headless\bin\Release\net10.0\Env3D.Host.Headless.dll call build.bat || (pause & exit /b 1)
start "" http://127.0.0.1:5170/
dotnet src\backend\Env3D.Host.Headless\bin\Release\net10.0\Env3D.Host.Headless.dll %*
