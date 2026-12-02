@echo off
REM 雙擊執行：繞過 PowerShell 執行原則來跑 setup_env.ps1
chcp 65001 >nul
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0setup_env.ps1"
pause
