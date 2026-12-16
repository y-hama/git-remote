@echo off
setlocal
chcp 65001 >nul
rem Environment3D ビルド (.NET 10 SDK と Node.js が必要)
cd /d "%~dp0"
where dotnet >nul 2>&1 || (echo .NET 10 SDK が見つかりません。https://dotnet.microsoft.com/ から導入してください。& exit /b 1)
where npm >nul 2>&1 || (echo Node.js が見つかりません。https://nodejs.org/ から導入してください。& exit /b 1)
dotnet build src\backend\Environment3D.sln -c Release -v q -nologo || exit /b 1
pushd src\frontend
if not exist node_modules call npm ci || (popd & exit /b 1)
call npm run build || (popd & exit /b 1)
popd
echo ビルド成功
