@echo off
setlocal
chcp 65001 >nul
rem 配布物を dist\ に作る (自己完結型 .NET + フロントのビルド済みファイル)。dist フォルダごとコピーすれば別の PC でも動く
cd /d "%~dp0"
where dotnet >nul 2>&1 || (echo .NET 10 SDK が見つかりません。& pause & exit /b 1)
where npm >nul 2>&1 || (echo Node.js が見つかりません。& pause & exit /b 1)
if exist dist rmdir /s /q dist
dotnet publish src\backend\Env3D.App.Windows -c Release -r win-x64 --self-contained true -v q -nologo -o dist || (pause & exit /b 1)
pushd src\frontend
if not exist node_modules call npm ci || (popd & pause & exit /b 1)
call npm run build || (popd & pause & exit /b 1)
popd
xcopy /e /i /q /y src\frontend\dist dist\wwwroot >nul || (pause & exit /b 1)
xcopy /e /i /q /y scenes\samples dist\scenes\samples >nul || (pause & exit /b 1)
if exist dist\scenes\samples\assets\*.e3mesh del /q dist\scenes\samples\assets\*.e3mesh
echo 配布物: %cd%\dist\Environment3D.exe
pause
