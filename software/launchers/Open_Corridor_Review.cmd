@echo off
setlocal
cd /d "%~dp0..\.." || exit /b 1
title OmniStereo PG200 - Development review
echo Sealed development examples only. Ctrl+C closes the local viewer.
python -s -B -X utf8 -u verification\v11_verify\contest_studio.py --review --open --port 18616
if errorlevel 1 (
  echo Check local development session files, calibration receipt and application version.
  pause
  exit /b 1
)
endlocal
