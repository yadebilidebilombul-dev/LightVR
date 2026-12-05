cmake_minimum_required(VERSION 3.16)
project(lightvr_driver LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Locate OpenVR SDK
if(NOT DEFINED OPENVR_ROOT_DIR)
    set(OPENVR_ROOT_DIR "C:/openvr-2.15.6")
endif()
set(OPENVR_INCLUDE_DIR "${OPENVR_ROOT_DIR}/headers")
set(OPENVR_LIB_DIR "${OPENVR_ROOT_DIR}/lib/win64")
find_library(OPENVR_API_LIB NAMES openvr_api PATHS "${OPENVR_LIB_DIR}" REQUIRED)

set(DRIVER_NAME "driver_lightvr")
set(DRIVER_STAGE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/driver_lightvr")
set(DRIVER_BIN_DIR "${DRIVER_STAGE_DIR}/bin/win64")

option(LIGHTVR_AUTO_DEPLOY "Deploy built driver_lightvr.dll and resources to SteamVR drivers directory" ON)
set(LIGHTVR_STEAMVR_DIR "C:/Program Files (x86)/Steam/steamapps/common/SteamVR/drivers/lightvr"
    CACHE PATH "Target SteamVR drivers/lightvr install directory")

# Portable protocol & pose core (unit-tested without OpenVR/Windows graphics deps)
add_library(lightvr_core STATIC
    src/protocol/wire_protocol.cpp
    src/protocol/udp_reassembler.cpp
    src/hmd/pose_tracker.cpp
)
target_include_directories(lightvr_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src")

# NVENC SDK (D3D11 zero-copy backend, delay-loaded nvEncodeAPI64.dll)
set(NVENC_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/nvenc")
find_library(NVENC_LIB nvencodeapi PATHS "${NVENC_SDK_ROOT}/Lib/win/x64" REQUIRED)

add_library(${DRIVER_NAME} SHARED
    src/hmd_driver_factory.cpp
    src/device_provider.cpp
    src/driverlog.cpp
    # Controller: 6DoF via SHM (OpticalMoves ball) + ESP32 binary UDP quat
    src/controller_device_driver.cpp
    src/tracking/ball_shm_reader.cpp
    src/tracking/esp32_imu_receiver.cpp
    src/config/driver_config.cpp
    src/hmd_device_driver.cpp
    src/video/d3d11_capture.cpp
    src/video/d3d11_video_converter.cpp
    src/video/nvenc_d3d11_encoder.cpp
    src/video/mf_h264_encoder.cpp
    src/video/jpeg_encoder.cpp
    src/video/video_pipeline.cpp
    src/transport/transport_manager.cpp
    src/transport/udp_transport.cpp
    src/transport/adb_tcp_transport.cpp
    "${NVENC_SDK_ROOT}/Samples/NvCodec/NvEncoder/NvEncoder.cpp"
    "${NVENC_SDK_ROOT}/Samples/NvCodec/NvEncoder/NvEncoderD3D11.cpp"
)

target_include_directories(${DRIVER_NAME} PRIVATE
    "${OPENVR_INCLUDE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${NVENC_SDK_ROOT}/Interface"
    "${NVENC_SDK_ROOT}/Samples/NvCodec/NvEncoder"
    "${NVENC_SDK_ROOT}/Samples/NvCodec"
    "${NVENC_SDK_ROOT}/Samples/Utils"
    "${NVENC_SDK_ROOT}/Samples"
)

target_compile_definitions(${DRIVER_NAME} PRIVATE
    WIN32
    _WIN32
    WIN32_LEAN_AND_MEAN
    NOMINMAX
    _CRT_SECURE_NO_WARNINGS
    USE_NVENC_ENCODING=1
)

target_link_libraries(${DRIVER_NAME} PRIVATE
    lightvr_core
    ${OPENVR_API_LIB}
    ${NVENC_LIB}
    delayimp
    ws2_32
    iphlpapi
    d3d11
    dxgi
    mf
    mfplat
    mfreadwrite
    mfuuid
    windowscodecs
    ole32
    oleaut32
    shlwapi
)

if(MSVC)
    target_link_options(${DRIVER_NAME} PRIVATE "/DELAYLOAD:nvEncodeAPI64.dll")
endif()

set_target_properties(${DRIVER_NAME} PROPERTIES
    PREFIX ""
    OUTPUT_NAME "driver_lightvr"
    RUNTIME_OUTPUT_DIRECTORY "${DRIVER_BIN_DIR}"
    RUNTIME_OUTPUT_DIRECTORY_DEBUG "${DRIVER_BIN_DIR}"
    RUNTIME_OUTPUT_DIRECTORY_RELEASE "${DRIVER_BIN_DIR}"
    RUNTIME_OUTPUT_DIRECTORY_RELWITHDEBINFO "${DRIVER_BIN_DIR}"
    RUNTIME_OUTPUT_DIRECTORY_MINSIZEREL "${DRIVER_BIN_DIR}"
)

if(LIGHTVR_AUTO_DEPLOY AND EXISTS "${LIGHTVR_STEAMVR_DIR}")
    add_custom_command(TARGET ${DRIVER_NAME} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E make_directory "${LIGHTVR_STEAMVR_DIR}/bin/win64"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different "$<TARGET_FILE:${DRIVER_NAME}>" "${LIGHTVR_STEAMVR_DIR}/bin/win64/driver_lightvr.dll"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different "${DRIVER_STAGE_DIR}/driver.vrdrivermanifest" "${LIGHTVR_STEAMVR_DIR}/driver.vrdrivermanifest"
        COMMAND ${CMAKE_COMMAND} -E copy_directory "${DRIVER_STAGE_DIR}/resources" "${LIGHTVR_STEAMVR_DIR}/resources"
        COMMENT "Deploying LightVR driver to ${LIGHTVR_STEAMVR_DIR}"
    )
endif()

# Unit Tests (CTest)
enable_testing()
add_executable(lightvr_protocol_tests tests/protocol_tests.cpp)
target_link_libraries(lightvr_protocol_tests PRIVATE lightvr_core)
add_test(NAME protocol_tests COMMAND lightvr_protocol_tests)

add_executable(lightvr_pose_tests tests/pose_tracker_tests.cpp)
target_link_libraries(lightvr_pose_tests PRIVATE lightvr_core)
add_test(NAME pose_tests COMMAND lightvr_pose_tests)
