@echo off
setlocal
cd /d "%~dp0..\.." || exit /b 1
title OmniStereo - restore this station after power loss
echo Close the station viewer first. Keep only this PG200 on the programmer.
echo Use the same fixed stereo rig, direct gigabit cable, PC and COM9.
echo This replaces FPGA SRAM. It does not write flash or change network settings.
choice /C NY /N /M "Direct cable confirmed. Restore the verified FPGA image? [Y/N] "
if not "%errorlevel%"=="2" exit /b 1
pwsh.exe -NoProfile -File verification\v11_verify\restore_station.ps1 -Program -IsolatedCable
if errorlevel 1 (
  echo Failed. Do not rely on the stream. See the preceding error.
  pause
  exit /b 1
)
call "%~dp0Open_Metric_Station.cmd"
endlocal
