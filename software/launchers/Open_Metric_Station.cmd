@echo off
setlocal
cd /d "%~dp0..\.." || exit /b 1
title OmniStereo PG200 - Calibrated OSC9
python -s -B -X utf8 -u verification\v11_verify\prepare_station.py
if errorlevel 1 (
  echo Check the local optical profile, SRAM session and native modules above.
  pause
  exit /b 1
)
echo PG200 live calibrated station. Keep this window open. Press Ctrl+C to release the receiver.
python -s -B -X utf8 -u verification\v11_verify\workstation.py --open --workers 2 --isolate-input --cartons --fast-cartons --verified-desk --voted-cartons --independent-sides --precision-lines
if errorlevel 1 (
  echo Cannot start. Verify the local SRAM session and close any other receiver on UDP 52010.
  pause
  exit /b 1
)
endlocal
