@echo off
setlocal EnableExtensions
cd /d "%~dp0"

echo ===============================================
echo  DB_AMR / dbo.TB_AMR TEST DATABASE CREATOR
echo ===============================================
echo.
set "DEFAULT_SERVER=localhost\SQLEXPRESS"
set /p "SQL_SERVER=SQL Server / Instance [%DEFAULT_SERVER%]: "
if not defined SQL_SERVER set "SQL_SERVER=%DEFAULT_SERVER%"
set "AMR_ID=Lab2m"

set "PYEXE="
if exist ".venv\Scripts\python.exe" set "PYEXE=.venv\Scripts\python.exe"
if not defined PYEXE if exist "venv\Scripts\python.exe" set "PYEXE=venv\Scripts\python.exe"
if not defined PYEXE set "PYEXE=python"

echo.
echo [INFO] Server: %SQL_SERVER%
echo [INFO] AMR ID: Lab2m (fixed)
echo.
"%PYEXE%" seer_client\create_db_amr_test.py --server "%SQL_SERVER%" --robot-id "%AMR_ID%"
set "RC=%ERRORLEVEL%"
echo.
if "%RC%"=="0" (
  echo [OK] DB_AMR / dbo.TB_AMR ready.
) else (
  echo [ERROR] Database creation failed. Check SQL Server service / Windows authentication.
)
pause
exit /b %RC%
