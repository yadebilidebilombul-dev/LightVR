cmake_minimum_required(VERSION 3.10)

set(TARGET_NAME lightvr)
set(DRIVER_NAME "driver_${TARGET_NAME}")
project(${TARGET_NAME} LANGUAGES CXX)

if(NOT DEFINED OPENVR_ROOT)
    set(OPENVR_ROOT "C:/openvr-2.15.6")
endif()

if(NOT EXISTS "${OPENVR_ROOT}/headers/openvr_driver.h")
    get_filename_component(OPENVR_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../openvr-2.15.6" ABSOLUTE)
endif()

if(NOT EXISTS "${OPENVR_ROOT}/headers/openvr_driver.h")
    message(FATAL_ERROR "OpenVR SDK not found. Set OPENVR_ROOT or place SDK at ${OPENVR_ROOT}")
endif()

if(WIN32)
    set(ARCH_TARGET win64)
elseif(APPLE)
    set(ARCH_TARGET osx32)
else()
    set(ARCH_TARGET linux64)
endif()

find_library(OPENVR_LIBRARIES
    NAMES openvr_api
    PATHS
        "${OPENVR_ROOT}/lib"
        "${OPENVR_ROOT}/bin"
    PATH_SUFFIXES
        win64
        linux64
        osx32
    NO_DEFAULT_PATH
)

if(NOT OPENVR_LIBRARIES)
    message(FATAL_ERROR "openvr_api library was not found in ${OPENVR_ROOT}")
endif()

set(OPENVR_INCLUDE_DIR "${OPENVR_ROOT}/headers")

add_library(${DRIVER_NAME} SHARED
    src/hmd_driver_factory.cpp
    src/device_provider.h
    src/device_provider.cpp
    src/hmd_device_driver.h
    src/hmd_device_driver.cpp
    src/controller_device_driver.h
    src/controller_device_driver.cpp
    src/video_generator.h
    src/video_generator.cpp
    src/driverlog.cpp
    src/driverlog.h
    # DISABLED: Old CamTracker - replaced by UDP tracking from camFind.py
    # src/camera_tracker.h
    # src/camera_tracker.cpp
    # DISABLED: LightVRBridge - replaced by TransportManager
    # ../lightvr_bridge/LightVRBridge.cpp
    # ../lightvr_bridge/LightVRBridge.h
    # DISABLED: LightVRBridgeClient - replaced by TransportManager
    # src/lightvr_bridge_client.h
    # src/lightvr_bridge_client.cpp
    # New transport layer
    src/transport_channel.h
    src/udp_transport_channel.h
    src/udp_transport_channel.cpp
    src/usb_transport_channel.h
    src/usb_transport_channel.cpp
    src/transport_manager.h
    src/transport_manager.cpp
)

# Add H.264 encoder files if enabled (FFmpeg - deprecated)
option(USE_H264_ENCODING "Enable H.264 encoding (FFmpeg - deprecated)" OFF)
if(USE_H264_ENCODING)
    target_sources(${DRIVER_NAME} PRIVATE
        src/h264_encoder.h
        src/h264_encoder.cpp
    )
    target_compile_definitions(${DRIVER_NAME} PRIVATE USE_H264_ENCODING=1)
endif()

# Add NVENC encoder files if enabled (NVIDIA hardware acceleration)
option(USE_NVENC_ENCODING "Enable NVENC H.264 encoding (NVIDIA GPU)" OFF)
if(USE_NVENC_ENCODING)
    # Set NVENC SDK path (user needs to download and extract SDK)
    if(NOT DEFINED NVENC_SDK_ROOT)
        set(NVENC_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/nvenc")
    endif()
    
    # Check if SDK exists
    if(EXISTS "${NVENC_SDK_ROOT}")
        # Check for CUDA installation
        find_path(CUDA_INCLUDE_DIR cuda.h
            PATHS
                ENV CUDA_PATH
                "C:/Program Files/NVIDIA GPU Computing Toolkit/CUDA/v12.0/include"
                "C:/Program Files/NVIDIA GPU Computing Toolkit/CUDA/v13.3/include"
                "C:/Program Files/NVIDIA GPU Computing Toolkit/CUDA/v*/include"
                "C:/Program Files/NVIDIA GPU Computing Toolkit/CUDA/include"
            DOC "CUDA include directory"
        )
        
        if(CUDA_INCLUDE_DIR)
            message(STATUS "CUDA found at ${CUDA_INCLUDE_DIR}")
            
            target_sources(${DRIVER_NAME} PRIVATE
                src/nvenc_encoder.h
                src/nvenc_encoder.cpp
                ${NVENC_SDK_ROOT}/Samples/NvCodec/NvEncoder/NvEncoder.cpp
                ${NVENC_SDK_ROOT}/Samples/NvCodec/NvEncoder/NvEncoderCuda.cpp
                ${NVENC_SDK_ROOT}/Samples/Utils/Logger.h
                ${NVENC_SDK_ROOT}/Samples/Utils/NvCodecUtils.h
            )
            # Include paths for NVENC SDK
            target_include_directories(${DRIVER_NAME} PRIVATE 
                ${NVENC_SDK_ROOT}/Interface
                ${NVENC_SDK_ROOT}/Samples/NvCodec/NvEncoder
                ${NVENC_SDK_ROOT}/Samples/NvCodec
                ${NVENC_SDK_ROOT}/Samples/Utils
                ${NVENC_SDK_ROOT}/Samples
                ${CUDA_INCLUDE_DIR}
            )
            
            target_compile_definitions(${DRIVER_NAME} PRIVATE USE_NVENC_ENCODING=1)
            
            # Link against CUDA library
            find_library(CUDA_LIB cuda.lib PATHS
                ${CUDA_INCLUDE_DIR}/../lib/x64
                ${CUDA_INCLUDE_DIR}/../lib64
                "C:/Program Files/NVIDIA GPU Computing Toolkit/CUDA/v12.0/lib/x64"
                "C:/Program Files/NVIDIA GPU Computing Toolkit/CUDA/v13.3/lib/x64"
            )
            if(CUDA_LIB)
                target_link_libraries(${DRIVER_NAME} PRIVATE ${CUDA_LIB})
            endif()
            
            # Link against NVENC library
            find_library(NVENC_LIB nvencodeapi.lib PATHS ${NVENC_SDK_ROOT}/Lib/win/x64)
            if(NVENC_LIB)
                target_link_libraries(${DRIVER_NAME} PRIVATE ${NVENC_LIB})
            endif()
            
            message(STATUS "NVENC SDK found at ${NVENC_SDK_ROOT}")
        else()
            message(WARNING "CUDA not found. NVENC encoding requires CUDA Toolkit. NVENC encoding will be disabled.")
            message(WARNING "Install CUDA Toolkit from https://developer.nvidia.com/cuda-downloads")
        endif()
    else()
        message(WARNING "NVENC SDK not found at ${NVENC_SDK_ROOT}. NVENC encoding will be disabled.")
    endif()
endif()

set_target_properties(${DRIVER_NAME} PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "$<1:${CMAKE_RUNTIME_OUTPUT_DIRECTORY}/${TARGET_NAME}/bin/${ARCH_TARGET}>"
)

target_include_directories(${DRIVER_NAME} PRIVATE ${OPENVR_INCLUDE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(${DRIVER_NAME} PRIVATE ${OPENVR_LIBRARIES} windowscodecs ole32 d3d11 dxgi mf mfplat mfreadwrite mfuuid shlwapi)

# Add compiler optimizations for release builds
if(CMAKE_BUILD_TYPE STREQUAL "Release")
    target_compile_options(${DRIVER_NAME} PRIVATE /O2 /Oi /Ot /Oy /GL)
    target_link_options(${DRIVER_NAME} PRIVATE /LTCG)
endif()

add_custom_command(
    TARGET ${DRIVER_NAME}
    PRE_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        ${CMAKE_CURRENT_SOURCE_DIR}/driver_lightvr
        ${CMAKE_RUNTIME_OUTPUT_DIRECTORY}/${TARGET_NAME}
)
