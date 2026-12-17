@echo off
setlocal
chcp 65001 >nul
rem Environment3D ビルド (.NET 10 SDK が必要。画面は Blazor で同じソリューションに含まれる)
cd /d "%~dp0"
where dotnet >nul 2>&1 || (echo .NET 10 SDK が見つかりません。https://dotnet.microsoft.com/ から導入してください。& exit /b 1)
dotnet build src\backend\Environment3D.sln -c Release -v q -nologo || exit /b 1
echo ビルド成功
