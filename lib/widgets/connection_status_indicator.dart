import 'package:flutter/material.dart';

import '../services/websocket_imu_service.dart';

class ConnectionStatusIndicator extends StatelessWidget {
  final WsConnectionState state;

  const ConnectionStatusIndicator({super.key, required this.state});

  @override
  Widget build(BuildContext context) {
    return Row(
      mainAxisSize: MainAxisSize.min,
      children: [
        Container(
          width: 12,
          height: 12,
          decoration: BoxDecoration(
            shape: BoxShape.circle,
            color: _getStatusColor(),
            boxShadow: [
              BoxShadow(
                color: _getStatusColor().withOpacity(0.5),
                blurRadius: 4,
                spreadRadius: 1,
              ),
            ],
          ),
        ),
        const SizedBox(width: 8),
        Text(
          _getStatusText(),
          style: TextStyle(
            color: _getStatusColor(),
            fontWeight: FontWeight.w500,
          ),
        ),
      ],
    );
  }

  Color _getStatusColor() {
    switch (state) {
      case WsConnectionState.disconnected:
        return Colors.grey;
      case WsConnectionState.connecting:
        return Colors.orange;
      case WsConnectionState.connected:
        return Colors.green;
      case WsConnectionState.reconnecting:
        return Colors.orange;
      case WsConnectionState.error:
        return Colors.red;
    }
  }

  String _getStatusText() {
    switch (state) {
      case WsConnectionState.disconnected:
        return 'Disconnected';
      case WsConnectionState.connecting:
        return 'Connecting...';
      case WsConnectionState.connected:
        return 'Connected';
      case WsConnectionState.reconnecting:
        return 'Reconnecting...';
      case WsConnectionState.error:
        return 'Error';
    }
  }
}
