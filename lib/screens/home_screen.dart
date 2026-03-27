import 'package:flutter/material.dart';
import 'package:flutter/services.dart';
import 'package:provider/provider.dart';

import '../config/server_config.dart';
import '../models/imu_data.dart';
import '../providers/imu_provider.dart';
import '../widgets/connection_status_indicator.dart';
import '../widgets/sensor_display_card.dart';

class HomeScreen extends StatefulWidget {
  const HomeScreen({super.key});

  @override
  State<HomeScreen> createState() => _HomeScreenState();
}

class _HomeScreenState extends State<HomeScreen> {
  late TextEditingController _ipController;
  late TextEditingController _portController;

  @override
  void initState() {
    super.initState();
    final provider = context.read<ImuProvider>();
    _ipController = TextEditingController(text: provider.serverIp);
    _portController = TextEditingController(text: provider.serverPort.toString());
  }

  @override
  void dispose() {
    _ipController.dispose();
    _portController.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      appBar: AppBar(
        title: const Text('IMU Data Transfer'),
        centerTitle: true,
        elevation: 0,
      ),
      body: Consumer<ImuProvider>(
        builder: (context, provider, child) {
          return SingleChildScrollView(
            padding: const EdgeInsets.all(16),
            child: Column(
              crossAxisAlignment: CrossAxisAlignment.stretch,
              children: [
                _buildServerConfigCard(provider),
                const SizedBox(height: 16),
                _buildStatusCard(provider),
                const SizedBox(height: 16),
                _buildControlButtons(provider),
                const SizedBox(height: 16),
                if (provider.errorMessage != null) ...[
                  _buildErrorCard(provider),
                  const SizedBox(height: 16),
                ],
                _buildSensorCards(provider),
              ],
            ),
          );
        },
      ),
    );
  }

  Widget _buildServerConfigCard(ImuProvider provider) {
    final isConnected = provider.isConnected;

    return Card(
      child: Padding(
        padding: const EdgeInsets.all(16),
        child: Column(
          crossAxisAlignment: CrossAxisAlignment.start,
          children: [
            const Text(
              'Server Configuration',
              style: TextStyle(
                fontSize: 16,
                fontWeight: FontWeight.bold,
              ),
            ),
            const SizedBox(height: 16),
            Row(
              children: [
                Expanded(
                  flex: 3,
                  child: TextField(
                    controller: _ipController,
                    decoration: const InputDecoration(
                      labelText: 'IP Address',
                      border: OutlineInputBorder(),
                      contentPadding: EdgeInsets.symmetric(
                        horizontal: 12,
                        vertical: 8,
                      ),
                    ),
                    enabled: !isConnected,
                    keyboardType: TextInputType.number,
                    inputFormatters: [
                      FilteringTextInputFormatter.allow(RegExp(r'[\d.]')),
                    ],
                    onChanged: (value) {
                      if (ServerConfig.isValidIpAddress(value)) {
                        provider.updateServerIp(value);
                      }
                    },
                  ),
                ),
                const SizedBox(width: 8),
                const Text(':', style: TextStyle(fontSize: 20)),
                const SizedBox(width: 8),
                Expanded(
                  flex: 1,
                  child: TextField(
                    controller: _portController,
                    decoration: const InputDecoration(
                      labelText: 'Port',
                      border: OutlineInputBorder(),
                      contentPadding: EdgeInsets.symmetric(
                        horizontal: 12,
                        vertical: 8,
                      ),
                    ),
                    enabled: !isConnected,
                    keyboardType: TextInputType.number,
                    inputFormatters: [
                      FilteringTextInputFormatter.digitsOnly,
                      LengthLimitingTextInputFormatter(5),
                    ],
                    onChanged: (value) {
                      final port = int.tryParse(value);
                      if (port != null && ServerConfig.isValidPort(port)) {
                        provider.updateServerPort(port);
                      }
                    },
                  ),
                ),
              ],
            ),
          ],
        ),
      ),
    );
  }

  Widget _buildStatusCard(ImuProvider provider) {
    return Card(
      child: Padding(
        padding: const EdgeInsets.all(16),
        child: Row(
          mainAxisAlignment: MainAxisAlignment.spaceBetween,
          children: [
            ConnectionStatusIndicator(state: provider.connectionState),
            if (provider.isConnected)
              Row(
                children: [
                  const Icon(Icons.send, size: 16, color: Colors.grey),
                  const SizedBox(width: 4),
                  Text(
                    'Frames: ${provider.framesSent}',
                    style: const TextStyle(
                      fontFamily: 'monospace',
                      fontWeight: FontWeight.w500,
                    ),
                  ),
                ],
              ),
          ],
        ),
      ),
    );
  }

  Widget _buildControlButtons(ImuProvider provider) {
    return Row(
      children: [
        Expanded(
          child: ElevatedButton.icon(
            onPressed: provider.isConnecting
                ? null
                : () {
                    if (provider.isConnected) {
                      provider.disconnect();
                    } else {
                      provider.connect();
                    }
                  },
            icon: Icon(
              provider.isConnected ? Icons.link_off : Icons.link,
            ),
            label: Text(
              provider.isConnected ? 'DISCONNECT' : 'CONNECT',
            ),
            style: ElevatedButton.styleFrom(
              backgroundColor:
                  provider.isConnected ? Colors.red : Colors.blue,
              foregroundColor: Colors.white,
              padding: const EdgeInsets.symmetric(vertical: 16),
            ),
          ),
        ),
        const SizedBox(width: 12),
        Expanded(
          child: ElevatedButton.icon(
            onPressed: provider.isConnected
                ? () => provider.toggleStreaming()
                : null,
            icon: Icon(
              provider.isStreaming ? Icons.stop : Icons.play_arrow,
            ),
            label: Text(
              provider.isStreaming ? 'STOP' : 'START',
            ),
            style: ElevatedButton.styleFrom(
              backgroundColor:
                  provider.isStreaming ? Colors.orange : Colors.green,
              foregroundColor: Colors.white,
              padding: const EdgeInsets.symmetric(vertical: 16),
            ),
          ),
        ),
      ],
    );
  }

  Widget _buildErrorCard(ImuProvider provider) {
    return Card(
      color: Colors.red[50],
      child: Padding(
        padding: const EdgeInsets.all(12),
        child: Row(
          children: [
            const Icon(Icons.error_outline, color: Colors.red),
            const SizedBox(width: 8),
            Expanded(
              child: Text(
                provider.errorMessage ?? '',
                style: const TextStyle(color: Colors.red),
              ),
            ),
            IconButton(
              icon: const Icon(Icons.close, size: 18),
              onPressed: () => provider.clearError(),
              color: Colors.red,
            ),
          ],
        ),
      ),
    );
  }

  Widget _buildSensorCards(ImuProvider provider) {
    final data = provider.currentData ?? ImuData.zero();

    return Column(
      children: [
        SensorDisplayCard(
          title: 'Accelerometer',
          unit: 'm/s²',
          data: data.accelerometer,
          color: Colors.purple,
        ),
        const SizedBox(height: 8),
        SensorDisplayCard(
          title: 'Gyroscope',
          unit: 'rad/s',
          data: data.gyroscope,
          color: Colors.teal,
        ),
        const SizedBox(height: 8),
        SensorDisplayCard(
          title: 'Magnetometer',
          unit: 'μT',
          data: data.magnetometer,
          color: Colors.indigo,
        ),
      ],
    );
  }
}
