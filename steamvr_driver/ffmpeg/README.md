# FFmpeg for H.264 Encoding

This directory contains the FFmpeg binary for H.264 video encoding in the LightVR SteamVR driver.

## Requirements

Place `ffmpeg.exe` in this directory to enable H.264 encoding support. The driver will look for FFmpeg in the following order:

1. `steamvr_driver/ffmpeg/ffmpeg.exe` (this directory)
2. `steamvr_driver/ffmpeg.exe` (driver root)
3. System PATH environment variable

## Download FFmpeg

1. Download FFmpeg for Windows from: https://ffmpeg.org/download.html
2. Extract the downloaded archive
3. Copy `ffmpeg.exe` to this directory
4. Verify the file size is approximately 50-100MB (full build)

## Configuration

The H.264 encoding is controlled by the compile-time flag `USE_H264_ENCODING` in `steamvr_driver/src/hmd_device_driver.h`:

```cpp
#ifndef USE_H264_ENCODING
#define USE_H264_ENCODING 0
#endif
```

Set `USE_H264_ENCODING` to 1 to enable H.264 encoding, 0 to use JPEG only.

## FFmpeg Command Line

The driver uses FFmpeg with the following low-latency configuration:

```
ffmpeg -f rawvideo -pix_fmt bgr24 -s {width}x{height} -i - -c:v libx264 -preset ultrafast -tune zerolatency -pix_fmt yuv420p -profile:v main -level 4.1 -f h264 -
```

- `-f rawvideo`: Raw video input from stdin
- `-pix_fmt bgr24`: BGR pixel format (matches driver output)
- `-s {width}x{height}`: Video dimensions (typically 1080x600)
- `-i -`: Input from stdin
- `-c:v libx264`: H.264 encoding
- `-preset ultrafast`: Fastest encoding preset
- `-tune zerolatency`: Optimized for low latency
- `-pix_fmt yuv420p`: Android MediaCodec-compatible 4:2:0 output
- `-profile:v main -level 4.1`: H.264 profile supported by typical Android hardware decoders
- `-f h264`: H.264 output format
- `-`: Output to stdout

## Troubleshooting

If H.264 encoding fails to initialize:

1. Verify `ffmpeg.exe` exists in this directory
2. Check the driver logs for "H264Encoder" messages
3. Ensure FFmpeg is compatible with your Windows version
4. The driver will automatically fall back to JPEG if FFmpeg is not available

## Performance

H.264 encoding provides:
- Better compression ratios than JPEG
- Hardware-accelerated decoding on Android devices
- Lower bandwidth usage
- Potentially lower latency with proper tuning

However, it adds ~50MB to the driver distribution and requires subprocess management overhead.