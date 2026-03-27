class ServerConfig {
  static const String defaultServerIp = '192.168.50.135';
  static const int defaultServerPort = 8765;
  static const int connectionTimeoutSeconds = 10;
  static const int reconnectionDelaySeconds = 3;
  static const int maxReconnectionAttempts = 5;
  static const int sensorSamplingIntervalMs = 10; // 100Hz
  static const int heartbeatIntervalSeconds = 30;

  static String getWebSocketUrl(String ip, int port) {
    return 'ws://$ip:$port';
  }

  static bool isValidIpAddress(String ip) {
    final ipPattern = RegExp(
      r'^((25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)\.){3}(25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)$',
    );
    return ipPattern.hasMatch(ip);
  }

  static bool isValidPort(int port) {
    return port > 0 && port <= 65535;
  }
}
