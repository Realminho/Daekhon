@echo off
setlocal EnableExtensions
cd /d "%~dp0"

set "CONFIG_FILE=%~dp0webui_launch_config.json"

echo ============================================================
echo  SEER AMR WebUI - AUTO CONFIG MODE
echo  Config: webui_launch_config.json
echo ============================================================
echo.

if not exist "%CONFIG_FILE%" (
  echo [ERROR] webui_launch_config.json not found.
  echo Create the file next to this BAT and try again.
  pause
  exit /b 1
)

call "%~dp0install_windows.bat"
if errorlevel 1 goto :fail

set "PYEXE=%~dp0.venv\Scripts\python.exe"
if not exist "%PYEXE%" goto :fail
"%PYEXE%" -I -c "import sys;print('Validated WebUI Python:',sys.executable)"
if errorlevel 1 goto :fail
set "SEER_WINDOWS_BOOTSTRAPPED=1"

echo.
echo Starting WebUI from JSON configuration...
cd /d "%~dp0seer_client"
rem External WebUI watchdog disabled; built-in Adapter recovery remains active.
set "SEER_WATCHDOG_ROOT="
set "SEER_WATCHDOG_RESUME="
set "SEER_WATCHDOG_HEALTH_TOKEN="
"%PYEXE%" run_webui.py --launch-config "%CONFIG_FILE%" --id SEER-AMR-222 --auto-charge --charge-cp CP7
set "RC=%ERRORLEVEL%"
cd /d "%~dp0"
if not "%RC%"=="0" (
  echo.
  echo [ERROR] WebUI exited with code %RC%.
  pause
)
exit /b %RC%

:fail
echo.
echo [ERROR] Setup or launch failed.
echo Check the messages above.
pause
exit /b 1
