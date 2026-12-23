@echo off
setlocal EnableExtensions
cd /d "%~dp0"

echo ============================================================
echo  Microsoft ODBC Driver for SQL Server - Auto Installer
echo ============================================================
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0install_msodbcsql18.ps1"
set "RC=%ERRORLEVEL%"
if not "%RC%"=="0" (
  echo.
  echo [ERROR] ODBC Driver installation failed. Code=%RC%
  exit /b %RC%
)
exit /b 0
