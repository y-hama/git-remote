@echo off
setlocal
chcp 65001 >nul
rem S12-T01 スパイクの実機確認用。使い方: run-spike.bat       (画像と入力の計測ページ)
rem                                       run-spike.bat dock  (ドッキングの確認ページ)
cd /d "%~dp0Env3D.Spike.Web"
where dotnet >nul 2>&1 || (echo .NET 10 SDK が見つかりません。& exit /b 1)
set SPIKE_PORT=5190
if /i "%1"=="dock" (set SPIKE_MODE=dock& set URL=http://127.0.0.1:5190/dock.html?renderer=always) else (set SPIKE_MODE=page& set URL=http://127.0.0.1:5190/?w=1280^&h=720)
start "" "%URL%"
dotnet run -c Release
