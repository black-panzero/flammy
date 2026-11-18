@echo off
rem Build Perceptx Studio for Windows (runs build.ps1 without changing the PowerShell execution policy).
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0build.ps1" %*
exit /b %ERRORLEVEL%
