#!/usr/bin/env bash
set -euo pipefail

echo "=== LightVR USB Setup (ADB Forward fallback) ==="
echo "Note: SteamVR LightVR driver also manages adb forward automatically."
echo "      USB Tethering (NCM/RNDIS) UDP is preferred when enabled on the phone."
echo

if ! command -v adb >/dev/null 2>&1; then
    echo "[ERROR] adb not found in PATH"
    exit 1
fi

adb devices
echo "Setting up ADB forward tcp:4048 -> tcp:4048..."
adb forward tcp:4048 tcp:4048

echo
echo "[OK] Active ADB forwards:"
adb forward --list
