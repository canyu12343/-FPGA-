@echo off
setlocal
pushd "%~dp0..\..\.."
python.exe -s -B -X utf8 -u verification\v10_verify\open_portal_v10.py --box
set "rc=%errorlevel%"
popd
if not "%rc%"=="0" pause
exit /b %rc%
