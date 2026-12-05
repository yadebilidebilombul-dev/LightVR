@echo off
setlocal
set "PATH=%~dp0;C:\msys64\ucrt64\bin;%PATH%"
echo Starting PS3 Eye Capture (640x480 @ 75 FPS)...
"%~dp0ps3eye_capture.exe" %*
endlocal
