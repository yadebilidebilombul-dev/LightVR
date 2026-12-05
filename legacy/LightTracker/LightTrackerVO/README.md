# LightTrackerVO - Visual Odometry + IMU Fusion

Experimental Visual Odometry system for head tracking using camera features and IMU sensor fusion.

## Features

- **Feature Detection**: ORB feature detector for finding keypoints in camera frames
- **Feature Tracking**: Lucas-Kanade optical flow for tracking features across frames
- **IMU Integration**: Receives IMU data from phone on port 8377 (WiFi transport)
- **Sensor Fusion**: Kalman filter fusing accelerometer, gyroscope, and VO data
- **SteamVR Output**: Sends fused position data to SteamVR via UDP on port 8888

## Installation

1. Install dependencies:
```bash
pip install -r requirements.txt
```

## Usage

1. Run the VO tracker:
```bash
python vo_tracker.py
```

2. Configure camera settings in the GUI:
   - Select camera index
   - Choose resolution (640x480, 1280x720, 1920x1080)
   - Adjust VO parameters (max features, scale factor)

3. Click "Start VO Tracking" to begin

4. The system will:
   - Capture frames from PS3 Eye camera
   - Detect and track visual features
   - Receive IMU data from phone on port 8377
   - Fuse data using Kalman filter
   - Send position to SteamVR (127.0.0.1:8888)

## IMU Data Format

The system expects JSON IMU data on UDP port 8377 with the following format:
```json
{
  "acc": [ax, ay, az],
  "gyro": [gx, gy, gz]
}
```

## Android App Configuration

To send IMU data to port 8377, you need to modify the LightVR_Agent Android app:

1. Add a second UDP sender for IMU data on port 8377
2. Send accelerometer and gyroscope data in JSON format
3. Use WiFi transport (not USB)

## SteamVR Output

Position data is sent as comma-separated values: `x,y,z` (meters)

## Notes

- This is an experimental first implementation
- VO scale factor may need calibration for your setup
- Kalman filter parameters can be tuned for better performance
- Camera calibration file (camera_params_FHD.npz) should be in parent directory
