@echo off
REM 雙擊執行：繞過 PowerShell 執行原則來跑 setup_env.ps1
REM 也可以在命令列加參數，例如  setup_env.bat -Tool conda
chcp 65001 >nul
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0setup_env.ps1" %*
set RC=%ERRORLEVEL%
pause
exit /b %RC%
