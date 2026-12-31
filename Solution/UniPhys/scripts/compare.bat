@echo off
rem Double-click: compare the drawing time of several versions on this PC (under 10 minutes). Close UniPhys first.
setlocal
cd /d "%~dp0.."
dotnet run --project scripts\compare -c Release -- drive "%CD%"
echo.
pause
