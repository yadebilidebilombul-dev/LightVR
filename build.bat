@echo off
setlocal EnableDelayedExpansion

set "ROOT_DIR=%~dp0"
if "%ROOT_DIR:~-1%"=="\" set "ROOT_DIR=%ROOT_DIR:~0,-1%"

set "TARGET=%~1"
if "%TARGET%"=="" set "TARGET=driver"

if /i "%TARGET%"=="driver" goto :build_driver
if /i "%TARGET%"=="optical" goto :build_optical
if /i "%TARGET%"=="android" goto :build_android
if /i "%TARGET%"=="all" goto :build_all

echo Usage: build.bat [driver^|optical^|android^|all]
echo   driver  - Build SteamVR driver ^(Release x64^) and run CTest ^(default^)
echo   optical - Build OpticalMoves ^(ps3eye_capture.exe^)
echo   android - Build LightVR_Agent APK and run unit tests
echo   all     - Build all targets
exit /b 1

:build_all
call :do_driver || exit /b 1
call :do_optical || exit /b 1
call :do_android || exit /b 1
echo.
echo [SUCCESS] All LightVR targets built successfully.
exit /b 0

:build_driver
call :do_driver || exit /b 1
exit /b 0

:build_optical
call :do_optical || exit /b 1
exit /b 0

:build_android
call :do_android || exit /b 1
exit /b 0

:do_driver
echo ==============================================
echo  Building LightVR SteamVR Driver ^(Release x64^)
echo ==============================================
cmake -S "%ROOT_DIR%\steamvr_driver" -B "%ROOT_DIR%\steamvr_driver\build" -A x64 -DLIGHTVR_AUTO_DEPLOY=ON
if errorlevel 1 (
    echo [ERROR] CMake configure failed!
    exit /b 1
)
cmake --build "%ROOT_DIR%\steamvr_driver\build" --config Release --parallel
if errorlevel 1 (
    echo [ERROR] Driver build failed!
    exit /b 1
)
ctest --test-dir "%ROOT_DIR%\steamvr_driver\build" -C Release --output-on-failure
if errorlevel 1 (
    echo [ERROR] Driver tests failed!
    exit /b 1
)
echo [OK] SteamVR driver built and tested.
exit /b 0

:do_optical
echo ==============================================
echo  Building OpticalMoves
echo ==============================================
pushd "%ROOT_DIR%\OpticalMoves"
call build.bat
set "ERR=%ERRORLEVEL%"
popd
if not "%ERR%"=="0" (
    echo [ERROR] OpticalMoves build failed!
    exit /b %ERR%
)
exit /b 0

:do_android
echo ==============================================
echo  Building LightVR_Agent ^(Android^)
echo ==============================================
pushd "%ROOT_DIR%\LightVR_Agent"
call gradlew.bat testDebugUnitTest assembleDebug --no-daemon
set "ERR=%ERRORLEVEL%"
popd
if not "%ERR%"=="0" (
    echo [ERROR] Android build failed!
    exit /b %ERR%
)
echo [OK] Android APK built and tested.
exit /b 0
