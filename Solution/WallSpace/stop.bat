@echo off
taskkill /im WallSpace.exe /f >nul 2>&1 && echo Stopped || echo Not running
