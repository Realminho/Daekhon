@echo off
setlocal EnableExtensions EnableDelayedExpansion
cd /d "%~dp0"

set "DEFAULT_AMR_IP=192.168.192.5"
set "CONFIG_FILE=%~dp0webui_launch_config.json"
set "SAVED_AMR_IPS="
set "AMR_IPS="

echo ============================================================
echo  SEER AMR WebUI - SAFE SQL FIRST TEST
echo  Auto Charge is NOT enabled by this launcher.
echo  Use ONE AMR first and keep the physical E-STOP within reach.
echo ============================================================
echo.

call "%~dp0install_windows.bat"
if errorlevel 1 goto :fail

set "PYEXE=%~dp0.venv\Scripts\python.exe"
if not exist "%PYEXE%" goto :fail
"%PYEXE%" -I -c "import sys;print('Validated WebUI Python:',sys.executable)"
if errorlevel 1 goto :fail
set "SEER_WINDOWS_BOOTSTRAPPED=1"

if exist "%CONFIG_FILE%" (
  for /f "usebackq delims=" %%I in (`powershell -NoProfile -ExecutionPolicy Bypass -Command "$ErrorActionPreference='SilentlyContinue'; $c=Get-Content -Raw -LiteralPath '%CONFIG_FILE%' ^| ConvertFrom-Json; if($c.amr_ips){[string]::Join(', ', @($c.amr_ips))}"`) do set "SAVED_AMR_IPS=%%I"
)
if not defined SAVED_AMR_IPS set "SAVED_AMR_IPS=%DEFAULT_AMR_IP%"

echo Enter ONE AMR IP for the first SQL test.
echo Press ENTER to use: !SAVED_AMR_IPS!
echo.
set /p "AMR_IPS=AMR IP: "
if not defined AMR_IPS set "AMR_IPS=!SAVED_AMR_IPS!"

echo.
echo Selected AMR IP: !AMR_IPS!
echo [SAFE TEST] Auto Charge launch flag is disabled.
echo.
cd /d "%~dp0seer_client"
rem External WebUI watchdog disabled; built-in Adapter recovery remains active.
set "SEER_WATCHDOG_ROOT="
set "SEER_WATCHDOG_RESUME="
set "SEER_WATCHDOG_HEALTH_TOKEN="
"%PYEXE%" run_webui.py --vehicle-ips "!AMR_IPS!" --id SEER-AMR-222 --remember-launch-ips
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
