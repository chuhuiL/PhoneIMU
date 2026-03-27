import 'dart:async';
import 'dart:convert';

import 'package:sensors_plus/sensors_plus.dart';
import 'package:web_socket_channel/web_socket_channel.dart';

import '../config/server_config.dart';
import '../models/imu_data.dart';

enum WsConnectionState {
  disconnected,
  connecting,
  connected,
  reconnecting,
  error,
}

class WebSocketImuService {
  WebSocketChannel? _channel;
  WsConnectionState _state = WsConnectionState.disconnected;
  String? _errorMessage;

  StreamSubscription? _accelerometerSubscription;
  StreamSubscription? _gyroscopeSubscription;
  StreamSubscription? _magnetometerSubscription;
  StreamSubscription? _wsSubscription;
  Timer? _heartbeatTimer;

  final Duration _sensorInterval = Duration(
    milliseconds: ServerConfig.sensorSamplingIntervalMs,
  );

  // Statistics
  int _framesSent = 0;
  int _frameId = 0;

  // Current sensor values
  Vector3 _currentAcc = Vector3.zero();
  Vector3 _currentGyro = Vector3.zero();
  Vector3 _currentMag = Vector3.zero();

  bool _isStreaming = false;
  Timer? _streamingTimer;

  // Stream controllers for UI updates
  final _stateController = StreamController<WsConnectionState>.broadcast();
  final _sensorDataController = StreamController<ImuData>.broadcast();
  final _statsController = StreamController<int>.broadcast();
  final _errorController = StreamController<String>.broadcast();

  // Getters
  Stream<WsConnectionState> get stateStream => _stateController.stream;
  Stream<ImuData> get sensorDataStream => _sensorDataController.stream;
  Stream<int> get statsStream => _statsController.stream;
  Stream<String> get errorStream => _errorController.stream;
  WsConnectionState get state => _state;
  bool get isStreaming => _isStreaming;
  int get framesSent => _framesSent;
  String? get errorMessage => _errorMessage;

  void _setState(WsConnectionState newState) {
    _state = newState;
    _stateController.add(newState);
  }

  Future<void> connect(String ip, int port) async {
    if (_state == WsConnectionState.connecting ||
        _state == WsConnectionState.connected) {
      return;
    }

    _setState(WsConnectionState.connecting);
    _errorMessage = null;

    try {
      final url = ServerConfig.getWebSocketUrl(ip, port);
      _channel = WebSocketChannel.connect(
        Uri.parse(url),
      );

      // Wait for connection to be established
      await _channel!.ready.timeout(
        Duration(seconds: ServerConfig.connectionTimeoutSeconds),
        onTimeout: () {
          throw TimeoutException('Connection timed out');
        },
      );

      _setState(WsConnectionState.connected);

      // Listen for incoming messages
      _wsSubscription = _channel!.stream.listen(
        (message) {
          // Handle server messages if needed
        },
        onError: (error) {
          _errorMessage = error.toString();
          _errorController.add(_errorMessage!);
          _setState(WsConnectionState.error);
          _cleanup();
        },
        onDone: () {
          if (_state == WsConnectionState.connected) {
            _setState(WsConnectionState.disconnected);
            _cleanup();
          }
        },
      );

      // Start heartbeat
      _startHeartbeat();
    } catch (e) {
      _errorMessage = e.toString();
      _errorController.add(_errorMessage!);
      _setState(WsConnectionState.error);
      _cleanup();
    }
  }

  void disconnect() {
    _stopStreaming();
    _cleanup();
    _setState(WsConnectionState.disconnected);
  }

  void _cleanup() {
    _heartbeatTimer?.cancel();
    _heartbeatTimer = null;
    _wsSubscription?.cancel();
    _wsSubscription = null;
    _channel?.sink.close();
    _channel = null;
  }

  void _startHeartbeat() {
    _heartbeatTimer?.cancel();
    _heartbeatTimer = Timer.periodic(
      Duration(seconds: ServerConfig.heartbeatIntervalSeconds),
      (_) {
        if (_state == WsConnectionState.connected && !_isStreaming) {
          _sendMessage({'type': 'heartbeat'});
        }
      },
    );
  }

  void startStreaming() {
    if (_state != WsConnectionState.connected || _isStreaming) {
      return;
    }

    _isStreaming = true;
    _framesSent = 0;
    _frameId = 0;

    // Subscribe to sensor streams
    _accelerometerSubscription = accelerometerEventStream(
      samplingPeriod: _sensorInterval,
    ).listen((AccelerometerEvent event) {
      _currentAcc = Vector3(x: event.x, y: event.y, z: event.z);
    });

    _gyroscopeSubscription = gyroscopeEventStream(
      samplingPeriod: _sensorInterval,
    ).listen((GyroscopeEvent event) {
      _currentGyro = Vector3(x: event.x, y: event.y, z: event.z);
    });

    _magnetometerSubscription = magnetometerEventStream(
      samplingPeriod: _sensorInterval,
    ).listen((MagnetometerEvent event) {
      _currentMag = Vector3(x: event.x, y: event.y, z: event.z);
    });

    // Start streaming timer at 100Hz
    _streamingTimer = Timer.periodic(_sensorInterval, (_) {
      _sendImuData();
    });
  }

  void stopStreaming() {
    _stopStreaming();
  }

  void _stopStreaming() {
    _isStreaming = false;
    _streamingTimer?.cancel();
    _streamingTimer = null;
    _accelerometerSubscription?.cancel();
    _accelerometerSubscription = null;
    _gyroscopeSubscription?.cancel();
    _gyroscopeSubscription = null;
    _magnetometerSubscription?.cancel();
    _magnetometerSubscription = null;
  }

  void _sendImuData() {
    if (_state != WsConnectionState.connected) return;

    final imuData = ImuData(
      timestamp: DateTime.now().millisecondsSinceEpoch / 1000.0,
      frameId: _frameId++,
      accelerometer: _currentAcc,
      gyroscope: _currentGyro,
      magnetometer: _currentMag,
    );

    _sendMessage(imuData.toJson());
    _framesSent++;
    _statsController.add(_framesSent);
    _sensorDataController.add(imuData);
  }

  void _sendMessage(Map<String, dynamic> message) {
    if (_channel != null && _state == WsConnectionState.connected) {
      try {
        _channel!.sink.add(jsonEncode(message));
      } catch (e) {
        _errorMessage = 'Failed to send message: $e';
        _errorController.add(_errorMessage!);
      }
    }
  }

  void dispose() {
    _stopStreaming();
    _cleanup();
    _stateController.close();
    _sensorDataController.close();
    _statsController.close();
    _errorController.close();
  }
}
