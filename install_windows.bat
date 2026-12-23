@echo off
setlocal EnableExtensions
cd /d "%~dp0"

set "PY="
where py >nul 2>nul
if not errorlevel 1 (
  for %%V in (3.11 3.12 3.13 3.14) do (
    if not defined PY (
      py -%%V -I -c "import struct,sys;assert struct.calcsize('P')==8" >nul 2>nul && set "PY=py -%%V"
    )
  )
)
if not defined PY (
  python -I -c "import struct,sys;assert struct.calcsize('P')==8;assert (3,11)<=sys.version_info[:2]<=(3,14)" >nul 2>nul
  if not errorlevel 1 set "PY=python"
)
if not defined PY (
  echo [ERROR] A working Python 3.11 through 3.14 x64 was not found.
  echo Install Python 3.11 x64, close this window and run again.
  goto :fail
)

echo Using local base Python: %PY%
echo [1/4] Validating or rebuilding the project .venv...
%PY% "%~dp0windows_runtime.py"
if errorlevel 1 goto :fail
set "VENV_PY=%~dp0.venv\Scripts\python.exe"
"%VENV_PY%" -I -c "import sys;print('Project Python:',sys.executable)"
if errorlevel 1 goto :fail

echo [2/4] Installing Python dependencies into the validated .venv...
"%VENV_PY%" -m pip install --upgrade pip setuptools wheel
if errorlevel 1 goto :fail
"%VENV_PY%" -m pip install -r "%~dp0requirements.txt"
if errorlevel 1 goto :fail

echo [3/4] Verifying pyodbc in the same .venv...
"%VENV_PY%" -c "import pyodbc;print('pyodbc OK:',pyodbc.version)"
if errorlevel 1 (
  "%VENV_PY%" -m pip install --upgrade "pyodbc>=5.1,<6"
  if errorlevel 1 goto :fail
)

echo [4/4] Checking Microsoft ODBC Driver for SQL Server...
call "%~dp0INSTALL_MSSQL_ODBC_DRIVER.bat"
if errorlevel 1 goto :fail
"%VENV_PY%" -c "import pyodbc,sys;d=pyodbc.drivers();print('ODBC drivers:',d);sys.exit(0 if any(('sql server' in x.lower() or 'freetds' in x.lower()) for x in d) else 2)"
if errorlevel 1 goto :fail
echo.
echo Installation complete. Project Python validation passed.
exit /b 0

:fail
echo.
echo Installation failed. WebUI was not started.
echo Check the Python/runtime or package error above.
exit /b 1
