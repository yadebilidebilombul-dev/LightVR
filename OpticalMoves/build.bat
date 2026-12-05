@echo off
setlocal
echo ==============================================
echo  Building PS3 Eye 75 FPS Capture with g++...
echo ==============================================

set "UCRT_BIN=C:\msys64\ucrt64\bin"
set "PATH=%~dp0;%UCRT_BIN%;%PATH%"

g++.exe -std=c++17 -O3 ^
    -I C:\msys64\ucrt64\include\opencv5 ^
    -I C:\msys64\ucrt64\include\libusb-1.0 ^
    -I "%~dp0third_party\PS3EYEDriver\src" ^
    main.cpp "%~dp0third_party\PS3EYEDriver\src\ps3eye.cpp" ^
    -L C:\msys64\ucrt64\lib ^
    -lopencv_core -lopencv_highgui -lopencv_imgproc -lopencv_imgcodecs -lopencv_calib -lopencv_objdetect -lopencv_geometry -lusb-1.0 ^
    -o ps3eye_capture.exe

if %ERRORLEVEL% equ 0 (
    echo [SUCCESS] Successfully compiled ps3eye_capture.exe
) else (
    echo [ERROR] Compilation failed!
)
endlocal
