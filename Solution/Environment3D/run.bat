@echo off
setlocal
chcp 65001 >nul
rem Environment3D 起動
rem   run.bat                    ビルド後、全シナリオを実行 (output\ に CSV)
rem   run.bat list               シナリオ一覧
rem   run.bat blackhole --steps 80000
cd /d "%~dp0"
call build.bat || (pause & exit /b 1)
if "%~1"=="" (
    bin\Environment3D.exe list
    echo.
    bin\Environment3D.exe all
    pause
) else (
    bin\Environment3D.exe %*
)
