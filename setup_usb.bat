@echo off
echo ========================================
echo  LightVR USB Setup (ADB Reverse)
echo ========================================
echo.

REM Check if ADB is available
where adb >nul 2>nul
if %ERRORLEVEL% neq 0 (
    echo [ERROR] ADB not found in PATH.
    echo.
    echo Install Android Platform Tools:
    echo   https://developer.android.com/tools/releases/platform-tools
    echo.
    echo Or add to PATH: C:\Users\%USERNAME%\AppData\Local\Android\Sdk\platform-tools
    echo.
    pause
    exit /b 1
)

REM Check if device is connected
echo Checking for connected devices...
adb devices 2>nul | findstr /R "device$" >nul 2>nul
if %ERRORLEVEL% neq 0 (
    echo [ERROR] No Android device connected.
    echo.
    echo 1. Connect phone via USB cable
    echo 2. Enable USB Debugging in Developer Options
    echo 3. Accept "Allow USB debugging" on the phone
    echo.
    pause
    exit /b 1
)

echo Device found!
echo.

REM Setup ADB reverse tunnels (adb reverse outputs to stderr, that's normal)
echo Setting up ADB reverse tunnels...
echo   PC video send  -^> Phone:4048 (TCP)
echo   PC sensor recv ^<- Phone:4049 (TCP)
echo.

adb reverse tcp:4048 tcp:4048 2>nul
adb reverse tcp:4049 tcp:4049 2>nul

echo.
echo Verifying tunnels:
adb reverse --list 2>nul
echo.
echo ========================================
echo  USB tunnels configured successfully!
echo ========================================
echo.
echo You can now start SteamVR.
echo The driver will auto-detect USB transport.
echo.
echo To remove tunnels: adb reverse --remove-all
echo.
pause
