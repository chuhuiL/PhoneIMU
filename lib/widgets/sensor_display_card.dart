import 'package:flutter/material.dart';

import '../models/imu_data.dart';

class SensorDisplayCard extends StatelessWidget {
  final String title;
  final String unit;
  final Vector3 data;
  final Color color;

  const SensorDisplayCard({
    super.key,
    required this.title,
    required this.unit,
    required this.data,
    required this.color,
  });

  @override
  Widget build(BuildContext context) {
    return Card(
      elevation: 2,
      child: Padding(
        padding: const EdgeInsets.all(16),
        child: Column(
          crossAxisAlignment: CrossAxisAlignment.start,
          children: [
            Row(
              children: [
                Container(
                  width: 4,
                  height: 20,
                  decoration: BoxDecoration(
                    color: color,
                    borderRadius: BorderRadius.circular(2),
                  ),
                ),
                const SizedBox(width: 8),
                Text(
                  title,
                  style: const TextStyle(
                    fontSize: 16,
                    fontWeight: FontWeight.bold,
                  ),
                ),
                const Spacer(),
                Text(
                  unit,
                  style: TextStyle(
                    fontSize: 12,
                    color: Colors.grey[600],
                  ),
                ),
              ],
            ),
            const SizedBox(height: 12),
            Row(
              mainAxisAlignment: MainAxisAlignment.spaceAround,
              children: [
                _buildAxisValue('X', data.x, Colors.red),
                _buildAxisValue('Y', data.y, Colors.green),
                _buildAxisValue('Z', data.z, Colors.blue),
              ],
            ),
          ],
        ),
      ),
    );
  }

  Widget _buildAxisValue(String axis, double value, Color axisColor) {
    return Column(
      children: [
        Text(
          axis,
          style: TextStyle(
            fontSize: 12,
            fontWeight: FontWeight.bold,
            color: axisColor,
          ),
        ),
        const SizedBox(height: 4),
        Text(
          value.toStringAsFixed(3),
          style: const TextStyle(
            fontSize: 16,
            fontFamily: 'monospace',
          ),
        ),
      ],
    );
  }
}
