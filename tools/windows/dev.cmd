@echo off
setlocal
set "MSYSTEM="
set "PSBIN=powershell"
where pwsh >nul 2>&1 && set "PSBIN=pwsh"
"%PSBIN%" -NoProfile -ExecutionPolicy Bypass -File "%~dp0dev.ps1" %*
endlocal & exit /b %ERRORLEVEL%
