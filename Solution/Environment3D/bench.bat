@echo off
setlocal
chcp 65001 >nul
rem Environment3D 実機計測 (設計 01 §12)。結果は bench-results\ に Markdown で出る
rem   引数の例: bench.bat --device cpu   (既定は CUDA を優先して自動選択)
cd /d "%~dp0"
where dotnet >nul 2>&1 || (echo .NET 10 SDK が見つかりません。& pause & exit /b 1)
dotnet run --project src\backend\bench\Env3D.Bench -c Release -v q -- %* || (pause & exit /b 1)
echo.
echo 計測が終わりました。bench-results フォルダの最新のファイルを Claude に渡してください。
pause
