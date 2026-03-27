import 'package:flutter_test/flutter_test.dart';

import 'package:imu_transfer/models/imu_data.dart';

void main() {
  test('Vector3 toJson returns correct format', () {
    const vector = Vector3(x: 1.0, y: 2.0, z: 3.0);
    final json = vector.toJson();

    expect(json['x'], 1.0);
    expect(json['y'], 2.0);
    expect(json['z'], 3.0);
  });

  test('ImuData toJson returns correct format', () {
    final imuData = ImuData(
      timestamp: 1234567890.123,
      frameId: 42,
      accelerometer: const Vector3(x: 1.0, y: 2.0, z: 3.0),
      gyroscope: const Vector3(x: 0.1, y: 0.2, z: 0.3),
      magnetometer: const Vector3(x: 10.0, y: 20.0, z: 30.0),
    );

    final json = imuData.toJson();

    expect(json['type'], 'imu_data');
    expect(json['timestamp'], 1234567890.123);
    expect(json['frame_id'], 42);
    expect(json['accelerometer']['x'], 1.0);
    expect(json['gyroscope']['y'], 0.2);
    expect(json['magnetometer']['z'], 30.0);
  });
}
