@echo off
setlocal
cd /d "%~dp0"
call "%~dp0START_WEBUI_MSSQL_WINDOWS_AUTH.bat"
exit /b %ERRORLEVEL%
