class Vector3 {
  final double x;
  final double y;
  final double z;

  const Vector3({required this.x, required this.y, required this.z});

  factory Vector3.zero() => const Vector3(x: 0, y: 0, z: 0);

  Map<String, dynamic> toJson() => {'x': x, 'y': y, 'z': z};

  @override
  String toString() => 'Vector3(x: ${x.toStringAsFixed(3)}, y: ${y.toStringAsFixed(3)}, z: ${z.toStringAsFixed(3)})';
}

class ImuData {
  final double timestamp;
  final int frameId;
  final Vector3 accelerometer;
  final Vector3 gyroscope;
  final Vector3 magnetometer;

  const ImuData({
    required this.timestamp,
    required this.frameId,
    required this.accelerometer,
    required this.gyroscope,
    required this.magnetometer,
  });

  factory ImuData.zero() => ImuData(
        timestamp: 0,
        frameId: 0,
        accelerometer: Vector3.zero(),
        gyroscope: Vector3.zero(),
        magnetometer: Vector3.zero(),
      );

  Map<String, dynamic> toJson() => {
        'type': 'imu_data',
        'timestamp': timestamp,
        'frame_id': frameId,
        'accelerometer': accelerometer.toJson(),
        'gyroscope': gyroscope.toJson(),
        'magnetometer': magnetometer.toJson(),
      };
}
