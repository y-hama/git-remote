@echo off
setlocal
chcp 65001 >nul
rem テストを実行する。test.bat all で長時間の検証テストも含める (画面の通し試験は Linux 側で実施)
cd /d "%~dp0"
set "FILTER=--filter Cost!=Long"
if /i "%~1"=="all" set "FILTER="
dotnet test src\backend\Environment3D.sln -c Release -nologo %FILTER% || exit /b 1
echo テスト成功
