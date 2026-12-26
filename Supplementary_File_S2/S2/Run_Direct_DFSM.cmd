@echo off
setlocal
pushd "%~dp0" || exit /b 1
title Bayesian DFSM - direct effort control
echo.
echo   ROS 2 Humble and Gazebo Fortress    DIRECT JOINT TORQUE
echo   The controller uses live joint feedback. The ankles are fixed.
echo.
echo   1   Watch the unloaded rig with DFSM at 25 ms
echo   2   Watch the 70 kg mannequin with DFSM at 25 ms
echo   3   Run the mannequin without a window at 25 ms
echo   4   Reproduce the full study with the 15 and 25 ms drives
echo   5   Run the mannequin without a window at 15 ms
echo   6   Reproduce the study without the Gazebo camera
echo   Q   Exit
choice /c 123456Q /n /m "Select [1-6, Q] "
if errorlevel 7 goto finish
if errorlevel 6 (set "RUN=study-no-camera") else if errorlevel 5 (set "RUN=mannequin-headless dual 15") else if errorlevel 4 (set "RUN=study") else if errorlevel 3 (set "RUN=mannequin-headless") else if errorlevel 2 (set "RUN=mannequin") else (set "RUN=rig")
echo Keep the trial open through automatic shutdown.
wsl.exe -d Ubuntu-22.04 -- bash ./run_direct.sh %RUN%
if errorlevel 1 (
  echo Trial stopped. See DIRECT_DFSM.md and the launch log.
) else (
  echo Open the latest folder under direct\runs for the results.
)
pause
:finish
popd
endlocal
