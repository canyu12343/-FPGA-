@echo off
setlocal
pwsh.exe -NoProfile -File "%~dp0..\..\..\verification\v10_verify\workbench_v10.ps1"
set "rc=%errorlevel%"
if "%rc%"=="1" pause
exit /b %rc%
