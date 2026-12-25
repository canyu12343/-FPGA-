@echo off
setlocal
cd /d "%~dp0..\.." || exit /b 1
title OmniStereo PG200 - Stereo_Eyes
python -s -B -X utf8 -u verification\v11_verify\parcel_view_entry.py eyes
if errorlevel 1 (
  echo Requires the live local station. See docs\V11_FIELD_PARCEL.md
  pause
  exit /b 1
)
endlocal
