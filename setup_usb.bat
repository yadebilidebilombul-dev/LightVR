@echo off
setlocal
echo === LightVR USB Setup (ADB Forward fallback) ===
echo Note: SteamVR LightVR driver also manages adb forward automatically via built-in watchdog.
echo       For lowest latency, you can enable USB Tethering ^(NCM/RNDIS^) on the phone instead.
echo.

adb devices
if errorlevel 1 (
    echo [ERROR] adb not found in PATH!
    exit /b 1
)

echo Setting up ADB forward tcp:4048 -^> tcp:4048...
adb forward tcp:4048 tcp:4048
if errorlevel 1 (
    echo [ERROR] Failed to configure adb forward. Make sure USB debugging is authorized.
    exit /b 1
)

echo.
echo [OK] Active ADB forwards:
adb forward --list
endlocal
