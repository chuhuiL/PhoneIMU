import 'dart:async';

import 'package:flutter/foundation.dart';
import 'package:shared_preferences/shared_preferences.dart';

import '../config/server_config.dart';
import '../models/imu_data.dart';
import '../services/websocket_imu_service.dart';

class ImuProvider with ChangeNotifier {
  final WebSocketImuService _wsService = WebSocketImuService();

  String _serverIp = ServerConfig.defaultServerIp;
  int _serverPort = ServerConfig.defaultServerPort;

  WsConnectionState _connectionState = WsConnectionState.disconnected;
  bool _isStreaming = false;
  ImuData? _currentData;
  int _framesSent = 0;
  String? _errorMessage;

  StreamSubscription? _stateSubscription;
  StreamSubscription? _dataSubscription;
  StreamSubscription? _statsSubscription;
  StreamSubscription? _errorSubscription;

  // Getters
  String get serverIp => _serverIp;
  int get serverPort => _serverPort;
  WsConnectionState get connectionState => _connectionState;
  bool get isStreaming => _isStreaming;
  ImuData? get currentData => _currentData;
  int get framesSent => _framesSent;
  String? get errorMessage => _errorMessage;

  bool get isConnected => _connectionState == WsConnectionState.connected;
  bool get isConnecting => _connectionState == WsConnectionState.connecting;
  bool get hasError => _connectionState == WsConnectionState.error;

  ImuProvider() {
    _initListeners();
    _loadSavedSettings();
  }

  void _initListeners() {
    _stateSubscription = _wsService.stateStream.listen((state) {
      _connectionState = state;
      if (state != WsConnectionState.connected) {
        _isStreaming = false;
      }
      notifyListeners();
    });

    _dataSubscription = _wsService.sensorDataStream.listen((data) {
      _currentData = data;
      notifyListeners();
    });

    _statsSubscription = _wsService.statsStream.listen((frames) {
      _framesSent = frames;
      notifyListeners();
    });

    _errorSubscription = _wsService.errorStream.listen((error) {
      _errorMessage = error;
      notifyListeners();
    });
  }

  Future<void> _loadSavedSettings() async {
    final prefs = await SharedPreferences.getInstance();
    _serverIp = prefs.getString('server_ip') ?? ServerConfig.defaultServerIp;
    _serverPort = prefs.getInt('server_port') ?? ServerConfig.defaultServerPort;
    notifyListeners();
  }

  Future<void> _saveSettings() async {
    final prefs = await SharedPreferences.getInstance();
    await prefs.setString('server_ip', _serverIp);
    await prefs.setInt('server_port', _serverPort);
  }

  void updateServerIp(String ip) {
    _serverIp = ip;
    _saveSettings();
    notifyListeners();
  }

  void updateServerPort(int port) {
    _serverPort = port;
    _saveSettings();
    notifyListeners();
  }

  Future<void> connect() async {
    _errorMessage = null;
    await _wsService.connect(_serverIp, _serverPort);
  }

  void disconnect() {
    _wsService.disconnect();
    _isStreaming = false;
    _framesSent = 0;
  }

  void toggleStreaming() {
    if (_isStreaming) {
      _wsService.stopStreaming();
      _isStreaming = false;
    } else {
      _wsService.startStreaming();
      _isStreaming = true;
    }
    notifyListeners();
  }

  void clearError() {
    _errorMessage = null;
    notifyListeners();
  }

  @override
  void dispose() {
    _stateSubscription?.cancel();
    _dataSubscription?.cancel();
    _statsSubscription?.cancel();
    _errorSubscription?.cancel();
    _wsService.dispose();
    super.dispose();
  }
}
