@echo off
setlocal
pushd "%~dp0" || exit /b 1
python -s -B -X utf8 "software\launchers\menu.py" %*
set "rc=%errorlevel%"
popd
if "%~1"=="" if not "%rc%"=="0" pause
exit /b %rc%
