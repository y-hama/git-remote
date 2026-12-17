@echo off
setlocal
chcp 65001 >nul
rem テストを実行する。test.bat all で長時間の検証テストも含める
cd /d "%~dp0"
set "FILTER=--filter Cost!=Long"
if /i "%~1"=="all" set "FILTER="
dotnet test src\backend\Environment3D.sln -c Release -nologo %FILTER% || exit /b 1
call scripts\find-node.bat || exit /b 1
pushd src\frontend
if not exist node_modules call npm ci || (popd & exit /b 1)
call npx tsc -b || (popd & exit /b 1)
call npx vitest run || (popd & exit /b 1)
popd
echo テスト成功
