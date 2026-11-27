# NVIDIA Video Codec SDK Integration

This directory is for the NVIDIA Video Codec SDK files required for hardware-accelerated H.264 encoding using NVENC.

## Setup Instructions

### 1. Download the NVIDIA Video Codec SDK

1. Visit the NVIDIA Developer website: https://developer.nvidia.com/Video-Codec-SDK
2. Download the latest version of the Video Codec SDK
3. Extract the SDK to this directory (`steamvr_driver/nvenc/`)

### 2. Required Files

After extraction, the directory structure should look like this:

```
nvenc/
├── Interface/
│   └── nvEncodeAPI.h
├── Samples/
│   ├── NvCodec/
│   │   └── NvEncoder/
│   │       ├── NvEncoder.h
│   │       ├── NvEncoder.cpp
│   │       ├── NvEncoderCuda.h
│   │       └── NvEncoderCuda.cpp
│   └── Utils/
│       ├── Logger.h
│       └── NvCodecUtils.h
├── Doc/
├── Lib/
└── README.md
```

### 3. Install CUDA Toolkit

NVENC encoding requires CUDA Toolkit to be installed:

1. Download CUDA Toolkit from: https://developer.nvidia.com/cuda-downloads
2. Install CUDA Toolkit (version 11.0 or later recommended)
3. Ensure CUDA is installed in the default location or set `CUDA_PATH` environment variable

### 4. Build Configuration

To enable NVENC encoding, set the CMake option:

```bash
cmake -DUSE_NVENC_ENCODING=ON ..
```

CMake will automatically detect CUDA and enable NVENC if both SDK and CUDA are found.

### 5. Requirements

- NVIDIA GPU (Kepler architecture or later)
- NVIDIA GPU driver with NVENC support
- CUDA Toolkit 11.0 or later
- Windows 10 or later

### 6. Runtime Dependencies

The NVENC DLL (`nvEncodeAPI64.dll`) is installed with the NVIDIA GPU driver and will be loaded at runtime. No additional DLL files need to be distributed with the driver.

## Troubleshooting

### "CUDA not found" Warning

If you see this warning during CMake configuration:
1. Install CUDA Toolkit from https://developer.nvidia.com/cuda-downloads
2. Ensure CUDA is installed in the default location (`C:/Program Files/NVIDIA GPU Computing Toolkit/CUDA/`)
3. Or set the `CUDA_PATH` environment variable to your CUDA installation directory

### "NVENC SDK not found" Warning

If you see this warning during CMake configuration:
1. Ensure the SDK is extracted to the correct directory (`steamvr_driver/nvenc/`)
2. Check that the `NVENC_SDK_ROOT` CMake variable points to the correct location
3. Verify the required header files exist in the expected locations

### "NVENC not available on this system"

This message appears during runtime if:
- No NVIDIA GPU is detected
- The GPU does not support NVENC
- The NVIDIA driver is too old or does not include NVENC support

The driver will automatically fall back to JPEG encoding in this case.

### Build Errors

If you encounter build errors related to NVENC:
1. Ensure the CUDA toolkit is properly installed
2. Check that the CUDA library can be found by CMake
3. Verify the SDK header files are accessible
4. Make sure both NVENC SDK and CUDA are installed

## Performance Benefits

When properly configured, NVENC encoding provides:
- **50-80% CPU reduction** (encoding moved to GPU)
- **20-40% latency reduction** (ultra-low latency mode)
- **Better compression efficiency** at the same bitrate
- **More stable frame rates** under load

## Current Status

- Basic NVENC encoder implementation: ✅ Complete
- Integration with driver: ✅ Complete
- SDK structure adaptation: ✅ Complete
- CUDA detection: ✅ Complete
- D3D11 direct interop: ⏳ Pending (currently using CUDA copy path)
- Asynchronous encoding: ✅ Complete
- Fallback to JPEG: ✅ Complete

## Future Improvements

- Implement D3D11-NVENC direct interop for zero-copy GPU-to-GPU transfer
- Add dynamic bitrate adjustment based on network conditions
- Implement NVENC JPEG encoding (if supported by hardware)
- Add support for HEVC/H.265 encoding
