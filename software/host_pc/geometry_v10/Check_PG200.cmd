@echo off
setlocal
pwsh.exe -NoProfile -File "%~dp0..\..\..\verification\v10_verify\workbench_v10.ps1" -Health
set "rc=%errorlevel%"
pause
exit /b %rc%
