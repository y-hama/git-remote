@echo off
taskkill /im WallSpace.exe /f >nul 2>&1 && echo 停止しました || echo 起動していません
