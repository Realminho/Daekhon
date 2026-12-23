@echo off
setlocal EnableExtensions
cd /d "%~dp0"

set "MOSQ="
where mosquitto.exe >nul 2>nul
if %errorlevel%==0 (
  for /f "delims=" %%I in ('where mosquitto.exe 2^>nul') do if not defined MOSQ set "MOSQ=%%I"
)
if not defined MOSQ if exist "%ProgramFiles%\mosquitto\mosquitto.exe" set "MOSQ=%ProgramFiles%\mosquitto\mosquitto.exe"
if not defined MOSQ if exist "%ProgramFiles(x86)%\mosquitto\mosquitto.exe" set "MOSQ=%ProgramFiles(x86)%\mosquitto\mosquitto.exe"

if defined MOSQ (
  echo [MQTT] Mosquitto already installed: %MOSQ%
  exit /b 0
)

echo [MQTT] Mosquitto is not installed. Trying WinGet automatic install...
where winget.exe >nul 2>nul
if errorlevel 1 (
  echo [ERROR] WinGet was not found, so Mosquitto could not be installed automatically.
  exit /b 1
)

winget install --id EclipseMosquitto.Mosquitto -e --source winget --accept-package-agreements --accept-source-agreements --silent --disable-interactivity
if errorlevel 1 (
  echo [ERROR] Mosquitto WinGet installation failed.
  exit /b 1
)

if exist "%ProgramFiles%\mosquitto\mosquitto.exe" (
  echo [MQTT] Mosquitto installation complete.
  exit /b 0
)
if exist "%ProgramFiles(x86)%\mosquitto\mosquitto.exe" (
  echo [MQTT] Mosquitto installation complete.
  exit /b 0
)
where mosquitto.exe >nul 2>nul
if %errorlevel%==0 (
  echo [MQTT] Mosquitto installation complete.
  exit /b 0
)

echo [ERROR] WinGet completed but mosquitto.exe was not found.
exit /b 1
