@echo off
setlocal
pushd "%~dp0" || exit /b 1
if not exist "Logs" mkdir "Logs"
"%~dp0X02ElderCareSimulator.exe" %* --x2-portable-grasp --grasp-bench --disable-bootstrap --ros-ip 127.0.0.1 --ros-port 7447 --sim-speed 1 --rgbd-hd --no-compressed-rgb --free-base --control-render-60hz -popupwindow -screen-fullscreen 0 -logFile "%~dp0Logs\Player.log"
set "playerExitCode=%errorlevel%"
popd
exit /b %playerExitCode%
