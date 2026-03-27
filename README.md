# IMU Transfer

A Flutter mobile app that streams real-time 9-axis IMU data (Accelerometer, Gyroscope, Magnetometer) to a PC via WebSocket at 100Hz.

## Features

- Real-time sensor data streaming at 100Hz
- WebSocket connection to PC server
- 9-axis IMU: Accelerometer + Gyroscope + Magnetometer
- Configurable server IP and port
- Connection status indicator
- Live sensor value display

## Setup

### Flutter App

1. Install dependencies:
```bash
cd IMU_Transfer
flutter pub get
```

2. Run on device:
```bash
flutter run
```

### PC Server

1. Install Python websockets:
```bash
pip install websockets
```

2. Run the server:
```bash
cd server
python imu_server.py --port 8765
```

## Usage

1. Start the Python server on your PC
2. Find your PC's IP address (run `ipconfig` on Windows or `ifconfig` on Linux/Mac)
3. Open the app on your phone
4. Enter the PC's IP address and port (default: 8765)
5. Tap **CONNECT**
6. Tap **START** to begin streaming

## Data Format

The app sends JSON messages at 100Hz:
```json
{
  "type": "imu_data",
  "timestamp": 1702648800.123,
  "frame_id": 12345,
  "accelerometer": {"x": 0.123, "y": -9.81, "z": 0.456},
  "gyroscope": {"x": 0.01, "y": -0.02, "z": 0.005},
  "magnetometer": {"x": 25.5, "y": -12.3, "z": 48.7}
}
```

## Dependencies

- `sensors_plus` - IMU sensor access
- `web_socket_channel` - WebSocket client
- `provider` - State management
- `shared_preferences` - Persist settings
