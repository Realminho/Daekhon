@echo off
setlocal EnableExtensions EnableDelayedExpansion
cd /d "%~dp0"

echo ============================================================
echo  SEER WebUI - Import old settings/actions
echo ============================================================
echo.
echo Enter the OLD Seer_adapter_client folder.
echo Example:
echo C:\Users\Lenovo\Downloads\OLD_FOLDER\Seer_adapter_client
echo.
set /p "OLD_ROOT=Old Seer_adapter_client folder: "
if not defined OLD_ROOT goto :cancel

rem Remove optional surrounding quotes.
set "OLD_ROOT=!OLD_ROOT:"=!"
if not exist "!OLD_ROOT!\seer_client\runtime" (
  echo.
  echo [ERROR] Cannot find:
  echo   !OLD_ROOT!\seer_client\runtime
  echo Check that you selected the Seer_adapter_client folder itself.
  pause
  exit /b 1
)

echo.
echo [1/4] Importing runtime settings, Actions/Recipes, docking data, SQL state...
if not exist "%~dp0seer_client\runtime" mkdir "%~dp0seer_client\runtime"
robocopy "!OLD_ROOT!\seer_client\runtime" "%~dp0seer_client\runtime" /E /COPY:DAT /DCOPY:DAT /R:1 /W:1 >nul
set "RC=!ERRORLEVEL!"
if !RC! GEQ 8 (
  echo [ERROR] Failed to copy runtime directory. Robocopy code: !RC!
  pause
  exit /b !RC!
)

echo [2/4] Importing AMR list and MQTT launch config...
if exist "!OLD_ROOT!\webui_launch_config.json" copy /Y "!OLD_ROOT!\webui_launch_config.json" "%~dp0webui_launch_config.json" >nul

echo [3/4] Importing WebUI credentials when present...
if exist "!OLD_ROOT!\seer_client\webui_credentials.toml" copy /Y "!OLD_ROOT!\seer_client\webui_credentials.toml" "%~dp0seer_client\webui_credentials.toml" >nul

echo [4/4] Importing optional fleet file when present...
if exist "!OLD_ROOT!\seer_client\seer-fleet.toml" copy /Y "!OLD_ROOT!\seer_client\seer-fleet.toml" "%~dp0seer_client\seer-fleet.toml" >nul

echo.
echo [OK] Old WebUI settings/actions were imported.
echo You can now start START_WEBUI.bat or START_WEBUI_AUTO_CONFIG.bat.
echo The next launch will reuse saved AMR identity by vehicle IP and keep these files.
pause
exit /b 0

:cancel
echo.
echo Cancelled.
pause
exit /b 1
