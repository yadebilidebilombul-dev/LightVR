#!/bin/bash
echo "========================================"
echo " LightVR USB Setup (ADB Reverse)"
echo "========================================"
echo

# Check if ADB is available
if ! command -v adb &> /dev/null; then
    echo "[ERROR] ADB not found."
    echo
    echo "Install:"
    echo "  Ubuntu/Debian: sudo apt install adb"
    echo "  Arch: sudo pacman -S android-tools"
    echo "  Or download: https://developer.android.com/tools/releases/platform-tools"
    exit 1
fi

# Check if device is connected
DEVICE_COUNT=$(adb devices | grep -c "device$")
if [ "$DEVICE_COUNT" -eq 0 ]; then
    echo "[ERROR] No Android device connected."
    echo
    echo "1. Connect phone via USB cable"
    echo "2. Enable USB Debugging in Developer Options"
    echo "3. Accept 'Allow USB debugging' on the phone"
    exit 1
fi

echo "Device found!"
echo

# Setup ADB reverse tunnels
echo "Setting up ADB reverse tunnels..."
echo "  PC video send  -> Phone:4048 (TCP)"
echo "  PC sensor recv <- Phone:4049 (TCP)"
echo

adb reverse tcp:4048 tcp:4048
if [ $? -ne 0 ]; then
    echo "[ERROR] Failed to setup video tunnel (tcp:4048)"
    exit 1
fi

adb reverse tcp:4049 tcp:4049
if [ $? -ne 0 ]; then
    echo "[ERROR] Failed to setup sensor tunnel (tcp:4049)"
    exit 1
fi

echo
echo "========================================"
echo " USB tunnels configured successfully!"
echo "========================================"
echo
echo "You can now start SteamVR."
echo "The driver will auto-detect USB transport."
echo
echo "To remove tunnels: adb reverse --remove-all"
