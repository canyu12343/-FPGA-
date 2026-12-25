@echo off
setlocal
cd /d "%~dp0..\..\.."
set "OPENBLAS_NUM_THREADS=1"
set "OMP_NUM_THREADS=1"
python -s -B -X utf8 -u "verification\v10_verify\ipad_continue_v10.py" --continue
if errorlevel 1 pause
endlocal
