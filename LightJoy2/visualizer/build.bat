@echo off
setlocal
cd /d "%~dp0"

echo Compiling LightJoy2 3D Visualizer...
g++ -O2 -Wall -Wextra -std=c++17 main.cpp -o visualizer.exe -lopengl32 -lgdi32 -luser32

if %ERRORLEVEL% NEQ 0 (
    echo.
    echo [ERROR] Build failed!
    exit /b %ERRORLEVEL%
)

echo.
echo [SUCCESS] Built visualizer.exe
echo Usage: visualizer.exe [COMx] [baud]
endlocal
