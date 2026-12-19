@echo off
setlocal
:: Run the PowerShell script, bypassing execution policy for the user
powershell.exe -ExecutionPolicy Bypass -NoProfile -File "%~dp0godotw.ps1" %*
exit /b %ERRORLEVEL%