# Legacy & Archived Files

Archived during workspace cleanup (Commit #2). These files are excluded from active builds:

- `lightvr_bridge/`, `lightvr_bridge_client/`: Early in-process bridge prototype superseded by `TransportManager`.
- `camera_tracker/`: Experimental OpenCV/optical tracker driver module disabled in `CMakeLists.txt`.
- `lightBackend_(old)_(DEPRECATED).py`: Legacy Python prototype backend.
- `ipd_client.py`: Standalone Tkinter IPD tuner for the old HTTP `:5000/ipd` endpoint.
- `debug_camera_receiver.py`: Standalone debug script for raw phone camera frames.
- `test_video_gen.cpp`: Old manual video generator scratch test.
- `ffmpeg/`: Deprecated `ffmpeg.exe` pipe encoder notes (superseded by NVENC D3D11 and MediaFoundation).
