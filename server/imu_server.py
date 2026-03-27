#!/usr/bin/env python3
"""
IMU WebSocket Server with Real-time 3D Orientation Plotting

Usage:
    python imu_server.py --port 8765 --filter complementary

Available filters:
    - raw: No filtering, accelerometer + magnetometer only
    - complementary: Complementary filter (default)
    - kalman: Extended Kalman Filter
    - madgwick: Madgwick AHRS filter
    - mahony: Mahony AHRS filter
    - eskf: Error-State Kalman Filter (quaternion-based, with gyro bias estimation)

Head Mounting Configuration:
    - Phone screen facing outward (same direction as face)
    - USB port on the right side of head
    - Phone rotated 90° clockwise when viewed from front

Requirements:
    pip install websockets numpy matplotlib
"""

import asyncio
import json
import argparse
import math
import threading
import queue
import subprocess
import re
import socket
from datetime import datetime
from abc import ABC, abstractmethod

try:
    import websockets
except ImportError:
    print("Error: websockets not found. Install with: pip install websockets")
    exit(1)

try:
    import numpy as np
except ImportError:
    print("Error: numpy not found. Install with: pip install numpy")
    exit(1)

try:
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    import matplotlib.animation as animation
    from matplotlib.widgets import Button
except ImportError:
    print("Error: matplotlib not found. Install with: pip install matplotlib")
    exit(1)


# =============================================================================
# Coordinate Transformation: Phone to Head
# =============================================================================

class CoordinateTransformer:
    """
    Transforms phone IMU coordinates to head coordinates.

    Phone mounting configuration:
    - Screen facing outward (same direction as face/forward)
    - USB port on the RIGHT side of head
    - Phone is rotated 90° clockwise when viewed from front

    Phone IMU coordinate system (standard Android/iOS):
    - X: points right (along phone width)
    - Y: points up (toward top of phone)
    - Z: points out of screen

    Head coordinate system (standard):
    - X: points RIGHT (toward right ear)
    - Y: points UP (toward top of head)
    - Z: points FORWARD (direction face is looking)

    Transformation (90° clockwise rotation around Z):
    - Head X (right) = Phone Y
    - Head Y (up) = -Phone X
    - Head Z (forward) = Phone Z
    """

    @staticmethod
    def transform_sensor_data(acc, gyro, mag):
        """
        Transform raw sensor data from phone coordinates to head coordinates.

        Args:
            acc: dict with phone accelerometer {x, y, z}
            gyro: dict with phone gyroscope {x, y, z}
            mag: dict with phone magnetometer {x, y, z}

        Returns:
            Transformed (acc, gyro, mag) in head coordinates
        """
        # Phone mounted: screen out, USB right
        # Rotation: 90° clockwise around Z-axis (when viewed from front)
        # head_x = phone_y, head_y = -phone_x, head_z = phone_z

        head_acc = {
            'x': acc['y'],      # Head right = Phone up
            'y': -acc['x'],     # Head up = -Phone right
            'z': acc['z']       # Head forward = Phone out of screen
        }

        head_gyro = {
            'x': gyro['y'],     # Head right = Phone up
            'y': -gyro['x'],    # Head up = -Phone right
            'z': gyro['z']      # Head forward = Phone out of screen
        }

        head_mag = {
            'x': mag['y'],      # Head right = Phone up
            'y': -mag['x'],     # Head up = -Phone right
            'z': mag['z']       # Head forward = Phone out of screen
        }

        return head_acc, head_gyro, head_mag

    @staticmethod
    def transform_orientation(roll, pitch, yaw):
        """
        Transform orientation angles from phone frame to head frame.

        Head orientation conventions:
        - Roll: Tilting head sideways (ear to shoulder)
        - Pitch: Nodding (looking up/down)
        - Yaw: Shaking head (looking left/right)

        Args:
            roll, pitch, yaw: Phone orientation in radians

        Returns:
            (head_roll, head_pitch, head_yaw) in radians
        """
        # After coordinate transformation:
        # Head roll (around forward Z) = Phone pitch (was around Y, now around new axis)
        # Head pitch (around right X) = -Phone roll (was around X, sign flip due to axis swap)
        # Head yaw (around up Y) = Phone yaw (around Z, same axis)

        head_roll = pitch       # Tilting sideways
        head_pitch = -roll      # Nodding up/down
        head_yaw = yaw          # Looking left/right

        return head_roll, head_pitch, head_yaw


# =============================================================================
# Base Filter Class
# =============================================================================

class OrientationFilter(ABC):
    """Abstract base class for orientation filters."""

    def __init__(self):
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.last_time = None
        self.initialized = False

    @abstractmethod
    def update(self, acc, gyro, mag, timestamp):
        """Update orientation estimate from sensor data."""
        pass

    def get_orientation_degrees(self):
        """Return orientation in degrees."""
        return (
            math.degrees(self.roll),
            math.degrees(self.pitch),
            math.degrees(self.yaw)
        )

    def reset(self):
        """Reset filter state."""
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.last_time = None
        self.initialized = False

    @staticmethod
    def normalize_angle(angle):
        """Normalize angle to [-pi, pi]."""
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle


# =============================================================================
# Filter 1: Raw (No Filter)
# =============================================================================

class RawFilter(OrientationFilter):
    """
    No filtering - direct calculation from accelerometer and magnetometer.
    Pros: No lag, shows true sensor readings
    Cons: Very noisy, no gyroscope integration
    """

    name = "Raw (No Filter)"

    def update(self, acc, gyro, mag, timestamp):
        ax, ay, az = acc['x'], acc['y'], acc['z']
        mx, my, mz = mag['x'], mag['y'], mag['z']

        # Roll and pitch from accelerometer
        self.roll = math.atan2(ay, math.sqrt(ax**2 + az**2))
        self.pitch = math.atan2(-ax, math.sqrt(ay**2 + az**2))

        # Tilt-compensated yaw from magnetometer
        cos_roll = math.cos(self.roll)
        sin_roll = math.sin(self.roll)
        cos_pitch = math.cos(self.pitch)
        sin_pitch = math.sin(self.pitch)

        mag_x = mx * cos_pitch + my * sin_roll * sin_pitch + mz * cos_roll * sin_pitch
        mag_y = my * cos_roll - mz * sin_roll
        self.yaw = math.atan2(-mag_y, mag_x)


# =============================================================================
# Filter 2: Complementary Filter
# =============================================================================

class ComplementaryFilter(OrientationFilter):
    """
    Complementary filter combining accelerometer/magnetometer with gyroscope.
    Pros: Simple, computationally efficient, good results
    Cons: Fixed alpha parameter, may not adapt to conditions
    """

    name = "Complementary"

    def __init__(self, alpha=0.98):
        super().__init__()
        self.alpha = alpha

    def update(self, acc, gyro, mag, timestamp):
        ax, ay, az = acc['x'], acc['y'], acc['z']
        gx, gy, gz = gyro['x'], gyro['y'], gyro['z']
        mx, my, mz = mag['x'], mag['y'], mag['z']

        # Calculate roll and pitch from accelerometer
        acc_roll = math.atan2(ay, math.sqrt(ax**2 + az**2))
        acc_pitch = math.atan2(-ax, math.sqrt(ay**2 + az**2))

        # Calculate yaw from magnetometer (tilt-compensated)
        cos_roll = math.cos(acc_roll)
        sin_roll = math.sin(acc_roll)
        cos_pitch = math.cos(acc_pitch)
        sin_pitch = math.sin(acc_pitch)

        mag_x = mx * cos_pitch + my * sin_roll * sin_pitch + mz * cos_roll * sin_pitch
        mag_y = my * cos_roll - mz * sin_roll
        mag_yaw = math.atan2(-mag_y, mag_x)

        if not self.initialized or self.last_time is None:
            self.roll = acc_roll
            self.pitch = acc_pitch
            self.yaw = mag_yaw
            self.last_time = timestamp
            self.initialized = True
            return

        dt = timestamp - self.last_time
        if dt <= 0 or dt > 1.0:
            dt = 0.01
        self.last_time = timestamp

        # Integrate gyroscope
        gyro_roll = self.roll + gx * dt
        gyro_pitch = self.pitch + gy * dt
        gyro_yaw = self.yaw + gz * dt

        # Complementary filter
        self.roll = self.alpha * gyro_roll + (1 - self.alpha) * acc_roll
        self.pitch = self.alpha * gyro_pitch + (1 - self.alpha) * acc_pitch
        self.yaw = self.alpha * gyro_yaw + (1 - self.alpha) * mag_yaw


# =============================================================================
# Filter 3: Kalman Filter
# =============================================================================

class KalmanFilter(OrientationFilter):
    """
    Extended Kalman Filter for orientation estimation.
    Pros: Optimal estimation, adapts to noise characteristics
    Cons: More computationally expensive, requires tuning
    """

    name = "Kalman"

    def __init__(self, process_noise=0.01, measurement_noise=0.1):
        super().__init__()
        # State: [roll, pitch, yaw]
        self.x = np.zeros(3)
        # Covariance matrix
        self.P = np.eye(3) * 0.1
        # Process noise
        self.Q = np.eye(3) * process_noise
        # Measurement noise
        self.R = np.eye(3) * measurement_noise

    def reset(self):
        super().reset()
        self.x = np.zeros(3)
        self.P = np.eye(3) * 0.1

    def update(self, acc, gyro, mag, timestamp):
        ax, ay, az = acc['x'], acc['y'], acc['z']
        gx, gy, gz = gyro['x'], gyro['y'], gyro['z']
        mx, my, mz = mag['x'], mag['y'], mag['z']

        # Measurement from accelerometer and magnetometer
        acc_roll = math.atan2(ay, math.sqrt(ax**2 + az**2))
        acc_pitch = math.atan2(-ax, math.sqrt(ay**2 + az**2))

        cos_roll = math.cos(acc_roll)
        sin_roll = math.sin(acc_roll)
        cos_pitch = math.cos(acc_pitch)
        sin_pitch = math.sin(acc_pitch)

        mag_x = mx * cos_pitch + my * sin_roll * sin_pitch + mz * cos_roll * sin_pitch
        mag_y = my * cos_roll - mz * sin_roll
        mag_yaw = math.atan2(-mag_y, mag_x)

        z = np.array([acc_roll, acc_pitch, mag_yaw])

        if not self.initialized or self.last_time is None:
            self.x = z.copy()
            self.last_time = timestamp
            self.initialized = True
            self.roll, self.pitch, self.yaw = self.x
            return

        dt = timestamp - self.last_time
        if dt <= 0 or dt > 1.0:
            dt = 0.01
        self.last_time = timestamp

        # Predict step
        gyro_input = np.array([gx, gy, gz]) * dt
        x_pred = self.x + gyro_input

        # Predicted covariance
        P_pred = self.P + self.Q

        # Update step
        S = P_pred + self.R
        K = P_pred @ np.linalg.inv(S)

        # Innovation (handle angle wrapping)
        innovation = z - x_pred
        innovation[2] = self.normalize_angle(innovation[2])

        # Updated state
        self.x = x_pred + K @ innovation
        self.x[0] = self.normalize_angle(self.x[0])
        self.x[1] = self.normalize_angle(self.x[1])
        self.x[2] = self.normalize_angle(self.x[2])

        # Updated covariance
        self.P = (np.eye(3) - K) @ P_pred

        self.roll, self.pitch, self.yaw = self.x


# =============================================================================
# Filter 4: Madgwick Filter
# =============================================================================

class MadgwickFilter(OrientationFilter):
    """
    Madgwick AHRS (Attitude and Heading Reference System) filter.
    Uses quaternion representation and gradient descent optimization.
    Pros: Excellent performance, handles magnetic distortion
    Cons: Beta parameter needs tuning
    """

    name = "Madgwick"

    def __init__(self, beta=0.1):
        super().__init__()
        self.beta = beta
        self.q = np.array([1.0, 0.0, 0.0, 0.0])

    def reset(self):
        super().reset()
        self.q = np.array([1.0, 0.0, 0.0, 0.0])

    def update(self, acc, gyro, mag, timestamp):
        ax, ay, az = acc['x'], acc['y'], acc['z']
        gx, gy, gz = gyro['x'], gyro['y'], gyro['z']
        mx, my, mz = mag['x'], mag['y'], mag['z']

        if not self.initialized or self.last_time is None:
            self.last_time = timestamp
            self.initialized = True
            acc_roll = math.atan2(ay, math.sqrt(ax**2 + az**2))
            acc_pitch = math.atan2(-ax, math.sqrt(ay**2 + az**2))
            self.q = self._euler_to_quaternion(acc_roll, acc_pitch, 0)

        dt = timestamp - self.last_time
        if dt <= 0 or dt > 1.0:
            dt = 0.01
        self.last_time = timestamp

        q = self.q

        # Normalize accelerometer
        acc_norm = math.sqrt(ax*ax + ay*ay + az*az)
        if acc_norm > 0:
            ax, ay, az = ax/acc_norm, ay/acc_norm, az/acc_norm

        # Normalize magnetometer
        mag_norm = math.sqrt(mx*mx + my*my + mz*mz)
        if mag_norm > 0:
            mx, my, mz = mx/mag_norm, my/mag_norm, mz/mag_norm

        # Reference direction of Earth's magnetic field
        hx = 2*mx*(0.5 - q[2]*q[2] - q[3]*q[3]) + 2*my*(q[1]*q[2] - q[0]*q[3]) + 2*mz*(q[1]*q[3] + q[0]*q[2])
        hy = 2*mx*(q[1]*q[2] + q[0]*q[3]) + 2*my*(0.5 - q[1]*q[1] - q[3]*q[3]) + 2*mz*(q[2]*q[3] - q[0]*q[1])
        bx = math.sqrt(hx*hx + hy*hy)
        bz = 2*mx*(q[1]*q[3] - q[0]*q[2]) + 2*my*(q[2]*q[3] + q[0]*q[1]) + 2*mz*(0.5 - q[1]*q[1] - q[2]*q[2])

        # Gradient descent corrective step
        f1 = 2*(q[1]*q[3] - q[0]*q[2]) - ax
        f2 = 2*(q[0]*q[1] + q[2]*q[3]) - ay
        f3 = 2*(0.5 - q[1]*q[1] - q[2]*q[2]) - az
        f4 = 2*bx*(0.5 - q[2]*q[2] - q[3]*q[3]) + 2*bz*(q[1]*q[3] - q[0]*q[2]) - mx
        f5 = 2*bx*(q[1]*q[2] - q[0]*q[3]) + 2*bz*(q[0]*q[1] + q[2]*q[3]) - my
        f6 = 2*bx*(q[0]*q[2] + q[1]*q[3]) + 2*bz*(0.5 - q[1]*q[1] - q[2]*q[2]) - mz

        # Jacobian
        j11, j12 = -2*q[2], 2*q[3]
        j13, j14 = -2*q[0], 2*q[1]
        j21, j22 = 2*q[1], 2*q[0]
        j23, j24 = 2*q[3], 2*q[2]
        j31, j32 = 0, -4*q[1]
        j33, j34 = -4*q[2], 0
        j41, j42 = -2*bz*q[2], 2*bz*q[3]
        j43, j44 = -4*bx*q[2] - 2*bz*q[0], -4*bx*q[3] + 2*bz*q[1]
        j51, j52 = -2*bx*q[3] + 2*bz*q[1], 2*bx*q[2] + 2*bz*q[0]
        j53, j54 = 2*bx*q[1] + 2*bz*q[3], -2*bx*q[0] + 2*bz*q[2]
        j61, j62 = 2*bx*q[2], 2*bx*q[3] - 4*bz*q[1]
        j63, j64 = 2*bx*q[0] - 4*bz*q[2], 2*bx*q[1]

        # Gradient
        grad0 = j11*f1 + j21*f2 + j31*f3 + j41*f4 + j51*f5 + j61*f6
        grad1 = j12*f1 + j22*f2 + j32*f3 + j42*f4 + j52*f5 + j62*f6
        grad2 = j13*f1 + j23*f2 + j33*f3 + j43*f4 + j53*f5 + j63*f6
        grad3 = j14*f1 + j24*f2 + j34*f3 + j44*f4 + j54*f5 + j64*f6

        # Normalize gradient
        grad_norm = math.sqrt(grad0*grad0 + grad1*grad1 + grad2*grad2 + grad3*grad3)
        if grad_norm > 0:
            grad0, grad1, grad2, grad3 = grad0/grad_norm, grad1/grad_norm, grad2/grad_norm, grad3/grad_norm

        # Quaternion derivative from gyroscope
        qDot0 = 0.5 * (-q[1]*gx - q[2]*gy - q[3]*gz)
        qDot1 = 0.5 * (q[0]*gx + q[2]*gz - q[3]*gy)
        qDot2 = 0.5 * (q[0]*gy - q[1]*gz + q[3]*gx)
        qDot3 = 0.5 * (q[0]*gz + q[1]*gy - q[2]*gx)

        # Apply feedback
        qDot0 -= self.beta * grad0
        qDot1 -= self.beta * grad1
        qDot2 -= self.beta * grad2
        qDot3 -= self.beta * grad3

        # Integrate
        q[0] += qDot0 * dt
        q[1] += qDot1 * dt
        q[2] += qDot2 * dt
        q[3] += qDot3 * dt

        # Normalize quaternion
        q_norm = math.sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3])
        self.q = q / q_norm

        # Convert to Euler angles
        self.roll, self.pitch, self.yaw = self._quaternion_to_euler(self.q)

    def _euler_to_quaternion(self, roll, pitch, yaw):
        cr, sr = math.cos(roll/2), math.sin(roll/2)
        cp, sp = math.cos(pitch/2), math.sin(pitch/2)
        cy, sy = math.cos(yaw/2), math.sin(yaw/2)

        return np.array([
            cr*cp*cy + sr*sp*sy,
            sr*cp*cy - cr*sp*sy,
            cr*sp*cy + sr*cp*sy,
            cr*cp*sy - sr*sp*cy
        ])

    def _quaternion_to_euler(self, q):
        sinr_cosp = 2 * (q[0]*q[1] + q[2]*q[3])
        cosr_cosp = 1 - 2 * (q[1]*q[1] + q[2]*q[2])
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2 * (q[0]*q[2] - q[3]*q[1])
        if abs(sinp) >= 1:
            pitch = math.copysign(math.pi/2, sinp)
        else:
            pitch = math.asin(sinp)

        siny_cosp = 2 * (q[0]*q[3] + q[1]*q[2])
        cosy_cosp = 1 - 2 * (q[2]*q[2] + q[3]*q[3])
        yaw = math.atan2(siny_cosp, cosy_cosp)

        return roll, pitch, yaw


# =============================================================================
# Filter 5: Mahony Filter
# =============================================================================

class MahonyFilter(OrientationFilter):
    """
    Mahony AHRS filter with PI controller.
    Pros: Computationally efficient, good for embedded systems
    Cons: May have slower convergence than Madgwick
    """

    name = "Mahony"

    def __init__(self, kp=1.0, ki=0.0):
        super().__init__()
        self.kp = kp
        self.ki = ki
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.integral_error = np.zeros(3)

    def reset(self):
        super().reset()
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.integral_error = np.zeros(3)

    def update(self, acc, gyro, mag, timestamp):
        ax, ay, az = acc['x'], acc['y'], acc['z']
        gx, gy, gz = gyro['x'], gyro['y'], gyro['z']
        mx, my, mz = mag['x'], mag['y'], mag['z']

        if not self.initialized or self.last_time is None:
            self.last_time = timestamp
            self.initialized = True
            acc_roll = math.atan2(ay, math.sqrt(ax**2 + az**2))
            acc_pitch = math.atan2(-ax, math.sqrt(ay**2 + az**2))
            self.q = self._euler_to_quaternion(acc_roll, acc_pitch, 0)

        dt = timestamp - self.last_time
        if dt <= 0 or dt > 1.0:
            dt = 0.01
        self.last_time = timestamp

        q = self.q

        # Normalize accelerometer
        acc_norm = math.sqrt(ax*ax + ay*ay + az*az)
        if acc_norm > 0:
            ax, ay, az = ax/acc_norm, ay/acc_norm, az/acc_norm

        # Normalize magnetometer
        mag_norm = math.sqrt(mx*mx + my*my + mz*mz)
        if mag_norm > 0:
            mx, my, mz = mx/mag_norm, my/mag_norm, mz/mag_norm

        # Reference direction of Earth's magnetic field
        hx = 2*mx*(0.5 - q[2]*q[2] - q[3]*q[3]) + 2*my*(q[1]*q[2] - q[0]*q[3]) + 2*mz*(q[1]*q[3] + q[0]*q[2])
        hy = 2*mx*(q[1]*q[2] + q[0]*q[3]) + 2*my*(0.5 - q[1]*q[1] - q[3]*q[3]) + 2*mz*(q[2]*q[3] - q[0]*q[1])
        bx = math.sqrt(hx*hx + hy*hy)
        bz = 2*mx*(q[1]*q[3] - q[0]*q[2]) + 2*my*(q[2]*q[3] + q[0]*q[1]) + 2*mz*(0.5 - q[1]*q[1] - q[2]*q[2])

        # Estimated direction of gravity and magnetic field
        vx = 2*(q[1]*q[3] - q[0]*q[2])
        vy = 2*(q[0]*q[1] + q[2]*q[3])
        vz = q[0]*q[0] - q[1]*q[1] - q[2]*q[2] + q[3]*q[3]

        wx = 2*bx*(0.5 - q[2]*q[2] - q[3]*q[3]) + 2*bz*(q[1]*q[3] - q[0]*q[2])
        wy = 2*bx*(q[1]*q[2] - q[0]*q[3]) + 2*bz*(q[0]*q[1] + q[2]*q[3])
        wz = 2*bx*(q[0]*q[2] + q[1]*q[3]) + 2*bz*(0.5 - q[1]*q[1] - q[2]*q[2])

        # Error is cross product
        ex = (ay*vz - az*vy) + (my*wz - mz*wy)
        ey = (az*vx - ax*vz) + (mz*wx - mx*wz)
        ez = (ax*vy - ay*vx) + (mx*wy - my*wx)

        # Integral feedback
        self.integral_error[0] += ex * dt
        self.integral_error[1] += ey * dt
        self.integral_error[2] += ez * dt

        # Apply feedback
        gx += self.kp * ex + self.ki * self.integral_error[0]
        gy += self.kp * ey + self.ki * self.integral_error[1]
        gz += self.kp * ez + self.ki * self.integral_error[2]

        # Integrate quaternion
        qDot0 = 0.5 * (-q[1]*gx - q[2]*gy - q[3]*gz)
        qDot1 = 0.5 * (q[0]*gx + q[2]*gz - q[3]*gy)
        qDot2 = 0.5 * (q[0]*gy - q[1]*gz + q[3]*gx)
        qDot3 = 0.5 * (q[0]*gz + q[1]*gy - q[2]*gx)

        q[0] += qDot0 * dt
        q[1] += qDot1 * dt
        q[2] += qDot2 * dt
        q[3] += qDot3 * dt

        # Normalize
        q_norm = math.sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3])
        self.q = q / q_norm

        self.roll, self.pitch, self.yaw = self._quaternion_to_euler(self.q)

    def _euler_to_quaternion(self, roll, pitch, yaw):
        cr, sr = math.cos(roll/2), math.sin(roll/2)
        cp, sp = math.cos(pitch/2), math.sin(pitch/2)
        cy, sy = math.cos(yaw/2), math.sin(yaw/2)

        return np.array([
            cr*cp*cy + sr*sp*sy,
            sr*cp*cy - cr*sp*sy,
            cr*sp*cy + sr*cp*sy,
            cr*cp*sy - sr*sp*cy
        ])

    def _quaternion_to_euler(self, q):
        sinr_cosp = 2 * (q[0]*q[1] + q[2]*q[3])
        cosr_cosp = 1 - 2 * (q[1]*q[1] + q[2]*q[2])
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2 * (q[0]*q[2] - q[3]*q[1])
        if abs(sinp) >= 1:
            pitch = math.copysign(math.pi/2, sinp)
        else:
            pitch = math.asin(sinp)

        siny_cosp = 2 * (q[0]*q[3] + q[1]*q[2])
        cosy_cosp = 1 - 2 * (q[2]*q[2] + q[3]*q[3])
        yaw = math.atan2(siny_cosp, cosy_cosp)

        return roll, pitch, yaw


# =============================================================================
# Filter 6: Error-State Kalman Filter (ESKF)
# =============================================================================

class ESKFFilter(OrientationFilter):
    """
    Error-State Kalman Filter for orientation estimation.

    Quaternion-based with online gyroscope bias estimation.
    Uses accelerometer for roll/pitch correction and magnetometer for yaw.
    Includes adaptive measurement gating to reject disturbances.

    Error-state vector (6D): [delta_theta(3), delta_bias_gyro(3)]
    Nominal state: quaternion q, gyro bias b
    """

    name = "ESKF"

    def __init__(self, gyro_noise=0.003, gyro_bias_noise=1e-4,
                 acc_noise=0.2, mag_noise=0.3):
        super().__init__()
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.bias_gyro = np.zeros(3)

        self.P = np.eye(6) * 0.01
        self.P[3:, 3:] = np.eye(3) * 1e-6

        self.Q_gyro = np.eye(3) * gyro_noise**2
        self.Q_bias = np.eye(3) * gyro_bias_noise**2

        self.R_acc = np.eye(3) * acc_noise**2
        self.R_mag_yaw = mag_noise**2  # scalar — yaw-only update

        # Magnetic reference: heading angle in world frame (not 3D vector)
        self.mag_heading_ref = None     # initial magnetic heading (rad)
        self.mag_ref_norm = None
        self.mag_ref_adapt_rate = 0.001  # slow adaptation of mag reference

        # Adaptive gating thresholds
        self.acc_gate = 0.15   # reject accel when |norm(a)/g - 1| > this
        self.mag_gate = 0.30   # reject mag when |norm(m)/ref - 1| > this

        # Initialization buffer
        self.init_samples = 50
        self.init_stillness_thresh = 0.5
        self._init_acc_buf = []
        self._init_gyro_buf = []
        self._init_mag_buf = []
        self._init_phase = True

    def reset(self):
        super().reset()
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.bias_gyro = np.zeros(3)
        self.P = np.eye(6) * 0.01
        self.P[3:, 3:] = np.eye(3) * 1e-6
        self.mag_heading_ref = None
        self.mag_ref_norm = None
        self._init_acc_buf = []
        self._init_gyro_buf = []
        self._init_mag_buf = []
        self._init_phase = True
        self._dt_ema = 0.005

    # ---- quaternion helpers ----

    @staticmethod
    def _quat_mult(p, r):
        """Hamilton product p * r, format [w, x, y, z]."""
        return np.array([
            p[0]*r[0] - p[1]*r[1] - p[2]*r[2] - p[3]*r[3],
            p[0]*r[1] + p[1]*r[0] + p[2]*r[3] - p[3]*r[2],
            p[0]*r[2] - p[1]*r[3] + p[2]*r[0] + p[3]*r[1],
            p[0]*r[3] + p[1]*r[2] - p[2]*r[1] + p[3]*r[0],
        ])

    @staticmethod
    def _quat_conj(q):
        return np.array([q[0], -q[1], -q[2], -q[3]])

    @staticmethod
    def _quat_to_rotation_matrix(q):
        w, x, y, z = q
        return np.array([
            [1 - 2*(y*y + z*z), 2*(x*y - w*z),     2*(x*z + w*y)],
            [2*(x*y + w*z),     1 - 2*(x*x + z*z), 2*(y*z - w*x)],
            [2*(x*z - w*y),     2*(y*z + w*x),     1 - 2*(x*x + y*y)],
        ])

    @staticmethod
    def _skew(v):
        return np.array([
            [0, -v[2], v[1]],
            [v[2], 0, -v[0]],
            [-v[1], v[0], 0],
        ])

    @staticmethod
    def _rotvec_to_quat(rv):
        """Rotation vector (axis*angle) to unit quaternion."""
        angle = np.linalg.norm(rv)
        if angle < 1e-12:
            return np.array([1.0, 0.0, 0.0, 0.0])
        half = angle / 2.0
        s = math.sin(half) / angle
        return np.array([math.cos(half), rv[0]*s, rv[1]*s, rv[2]*s])

    @staticmethod
    def _quaternion_to_euler(q):
        w, x, y, z = q
        sinr_cosp = 2 * (w*x + y*z)
        cosr_cosp = 1 - 2 * (x*x + y*y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2 * (w*y - z*x)
        sinp = np.clip(sinp, -1.0, 1.0)
        pitch = math.asin(sinp)

        siny_cosp = 2 * (w*z + x*y)
        cosy_cosp = 1 - 2 * (y*y + z*z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return roll, pitch, yaw

    @staticmethod
    def _euler_to_quaternion(roll, pitch, yaw):
        cr, sr = math.cos(roll/2), math.sin(roll/2)
        cp, sp = math.cos(pitch/2), math.sin(pitch/2)
        cy, sy = math.cos(yaw/2), math.sin(yaw/2)
        return np.array([
            cr*cp*cy + sr*sp*sy,
            sr*cp*cy - cr*sp*sy,
            cr*sp*cy + sr*cp*sy,
            cr*cp*sy - sr*sp*cy,
        ])

    # ---- RK4 quaternion integration ----

    def _quat_derivative(self, q, omega):
        """Quaternion derivative: dq/dt = 0.5 * q * [0, omega]."""
        ox, oy, oz = omega
        return 0.5 * np.array([
            -q[1]*ox - q[2]*oy - q[3]*oz,
             q[0]*ox + q[2]*oz - q[3]*oy,
             q[0]*oy - q[1]*oz + q[3]*ox,
             q[0]*oz + q[1]*oy - q[2]*ox,
        ])

    def _integrate_gyro_rk4(self, q, omega, dt):
        """4th-order Runge-Kutta quaternion integration."""
        k1 = self._quat_derivative(q, omega)
        k2 = self._quat_derivative(q + 0.5*dt*k1, omega)
        k3 = self._quat_derivative(q + 0.5*dt*k2, omega)
        k4 = self._quat_derivative(q + dt*k3, omega)
        q_new = q + (dt/6.0) * (k1 + 2*k2 + 2*k3 + k4)
        return q_new / np.linalg.norm(q_new)

    def _tilt_compensated_heading(self, acc, mag_vec, R):
        """Compute magnetic heading using rotation matrix for tilt compensation."""
        # Rotate mag to world frame, extract horizontal heading
        m_world = R @ mag_vec
        heading = math.atan2(-m_world[1], m_world[0])
        return heading

    # ---- main update ----

    def update(self, acc, gyro, mag, timestamp):
        ax, ay, az = acc['x'], acc['y'], acc['z']
        gx, gy, gz = gyro['x'], gyro['y'], gyro['z']
        mx, my, mz = mag['x'], mag['y'], mag['z']

        acc_vec = np.array([ax, ay, az])
        mag_vec = np.array([mx, my, mz])
        gyro_vec = np.array([gx, gy, gz])
        acc_norm = np.linalg.norm(acc_vec)
        mag_norm = np.linalg.norm(mag_vec)

        # ---- MULTI-FRAME INITIALIZATION ----
        if self._init_phase:
            gyro_norm = np.linalg.norm(gyro_vec)

            # Only collect samples when device is still
            if gyro_norm < self.init_stillness_thresh and acc_norm > 1e-6:
                self._init_acc_buf.append(acc_vec.copy())
                self._init_gyro_buf.append(gyro_vec.copy())
                if mag_norm > 1e-6:
                    self._init_mag_buf.append(mag_vec.copy())
            else:
                # Device moving — clear buffer and start over
                self._init_acc_buf.clear()
                self._init_gyro_buf.clear()
                self._init_mag_buf.clear()

            # Not enough samples yet
            if len(self._init_acc_buf) < self.init_samples:
                self.last_time = timestamp
                return

            # --- Enough still samples collected: compute initial state ---
            avg_acc = np.mean(self._init_acc_buf, axis=0)
            avg_gyro = np.mean(self._init_gyro_buf, axis=0)

            # Gyro bias = average gyro reading at rest (should be ~0 if unbiased)
            self.bias_gyro = avg_gyro.copy()

            # Roll/pitch from averaged accelerometer
            acc_roll = math.atan2(avg_acc[1], math.sqrt(avg_acc[0]**2 + avg_acc[2]**2))
            acc_pitch = math.atan2(-avg_acc[0], math.sqrt(avg_acc[1]**2 + avg_acc[2]**2))

            # Yaw from averaged magnetometer
            mag_yaw = 0.0
            if len(self._init_mag_buf) >= self.init_samples // 2:
                avg_mag = np.mean(self._init_mag_buf, axis=0)
                amn = np.linalg.norm(avg_mag)
                if amn > 1e-6:
                    mmx, mmy, mmz = avg_mag
                    cr = math.cos(acc_roll)
                    sr = math.sin(acc_roll)
                    cp = math.cos(acc_pitch)
                    sp = math.sin(acc_pitch)
                    mag_x = mmx*cp + mmy*sr*sp + mmz*cr*sp
                    mag_y = mmy*cr - mmz*sr
                    mag_yaw = math.atan2(-mag_y, mag_x)

            self.q = self._euler_to_quaternion(acc_roll, acc_pitch, mag_yaw)
            self.q /= np.linalg.norm(self.q)

            # Set magnetic heading reference
            if len(self._init_mag_buf) >= self.init_samples // 2:
                avg_mag = np.mean(self._init_mag_buf, axis=0)
                amn = np.linalg.norm(avg_mag)
                if amn > 1e-6:
                    R_init = self._quat_to_rotation_matrix(self.q)
                    self.mag_heading_ref = self._tilt_compensated_heading(
                        avg_acc, avg_mag / amn, R_init)
                    self.mag_ref_norm = amn

            self.roll, self.pitch, self.yaw = self._quaternion_to_euler(self.q)
            self.last_time = timestamp
            self.initialized = True
            self._init_phase = False

            # Free buffers
            self._init_acc_buf = []
            self._init_gyro_buf = []
            self._init_mag_buf = []

            print(f"\n[ESKF] Initialized | bias_gyro: [{self.bias_gyro[0]:+.4f}, {self.bias_gyro[1]:+.4f}, {self.bias_gyro[2]:+.4f}] rad/s"
                  f" | R:{math.degrees(self.roll):+.1f} P:{math.degrees(self.pitch):+.1f} Y:{math.degrees(self.yaw):+.1f}")
            return

        dt = timestamp - self.last_time
        if dt <= 0 or dt > 1.0:
            dt = 0.01
        self.last_time = timestamp

        # Bias-corrected gyroscope
        omega = np.array([gx, gy, gz]) - self.bias_gyro

        # =========================================================
        # PREDICT: RK4 quaternion integration (less drift than Euler)
        # =========================================================
        self.q = self._integrate_gyro_rk4(self.q, omega, dt)

        # Error-state transition matrix (6x6)
        F = np.eye(6)
        F[0:3, 0:3] = np.eye(3) - self._skew(omega) * dt
        F[0:3, 3:6] = -np.eye(3) * dt

        # Discrete process noise
        Q_d = np.zeros((6, 6))
        Q_d[0:3, 0:3] = self.Q_gyro * dt
        Q_d[3:6, 3:6] = self.Q_bias * dt

        self.P = F @ self.P @ F.T + Q_d

        # Current rotation matrix (used by both updates)
        R = self._quat_to_rotation_matrix(self.q)

        # Accumulated error-state correction
        dx = np.zeros(6)

        # =========================================================
        # UPDATE 1: Accelerometer (corrects roll & pitch)
        # =========================================================
        if acc_norm > 1e-6:
            acc_unit = acc_vec / acc_norm
            g_ref = 9.81 if acc_norm > 2.0 else 1.0
            gravity_error = abs(acc_norm / g_ref - 1.0)

            if gravity_error < self.acc_gate:
                R_acc_adaptive = self.R_acc
            elif gravity_error < self.acc_gate * 3:
                scale = 1.0 + 50.0 * (gravity_error - self.acc_gate)
                R_acc_adaptive = self.R_acc * scale
            else:
                R_acc_adaptive = None

            if R_acc_adaptive is not None:
                g_world = np.array([0.0, 0.0, 1.0])
                g_pred = R.T @ g_world
                y_acc = acc_unit - g_pred

                H_acc = np.zeros((3, 6))
                H_acc[0:3, 0:3] = self._skew(g_pred)

                S_acc = H_acc @ self.P @ H_acc.T + R_acc_adaptive
                K_acc = self.P @ H_acc.T @ np.linalg.inv(S_acc)

                dx += K_acc @ y_acc
                self.P = (np.eye(6) - K_acc @ H_acc) @ self.P
                self.P = (self.P + self.P.T) / 2

        # =========================================================
        # UPDATE 2: Magnetometer — YAW ONLY (scalar update)
        # =========================================================
        if mag_norm > 1e-6 and self.mag_heading_ref is not None:
            mag_unit = mag_vec / mag_norm

            if self.mag_ref_norm is not None:
                mag_strength_err = abs(mag_norm / self.mag_ref_norm - 1.0)
            else:
                mag_strength_err = 0.0

            if mag_strength_err < self.mag_gate:
                r_mag_scale = 1.0
            elif mag_strength_err < self.mag_gate * 3:
                r_mag_scale = 1.0 + 30.0 * (mag_strength_err - self.mag_gate)
            else:
                r_mag_scale = None

            if r_mag_scale is not None:
                heading_meas = self._tilt_compensated_heading(acc_vec, mag_unit, R)
                _, _, current_yaw = self._quaternion_to_euler(self.q)

                y_heading = heading_meas - current_yaw
                y_heading = (y_heading + math.pi) % (2 * math.pi) - math.pi

                h_yaw = np.zeros(6)
                h_yaw[0:3] = R.T @ np.array([0.0, 0.0, 1.0])
                H_yaw = h_yaw.reshape(1, 6)

                R_yaw = np.array([[self.R_mag_yaw * r_mag_scale]])
                S_yaw = H_yaw @ self.P @ H_yaw.T + R_yaw
                K_yaw = (self.P @ H_yaw.T) / S_yaw[0, 0]

                dx += (K_yaw @ np.array([y_heading])).flatten()
                self.P = (np.eye(6) - K_yaw @ H_yaw) @ self.P
                self.P = (self.P + self.P.T) / 2

                self.mag_heading_ref += self.mag_ref_adapt_rate * y_heading
                self.mag_heading_ref = (self.mag_heading_ref + math.pi) % (2*math.pi) - math.pi
                if self.mag_ref_norm is not None:
                    self.mag_ref_norm += 0.001 * (mag_norm - self.mag_ref_norm)

        # =========================================================
        # INJECT: apply error-state correction to nominal state
        # =========================================================
        delta_theta = dx[0:3]
        delta_bias = dx[3:6]

        correction_q = self._rotvec_to_quat(delta_theta)
        self.q = self._quat_mult(self.q, correction_q)
        self.q /= np.linalg.norm(self.q)

        self.bias_gyro += delta_bias
        self.bias_gyro = np.clip(self.bias_gyro, -0.5, 0.5)

        # ESKF reset: rotate covariance by the correction
        G = np.eye(6)
        G[0:3, 0:3] = np.eye(3) - self._skew(delta_theta / 2)
        self.P = G @ self.P @ G.T
        self.P = (self.P + self.P.T) / 2

        # Clamp covariance diagonal to prevent divergence
        for i in range(6):
            self.P[i, i] = np.clip(self.P[i, i], 1e-10, 1.0)

        self.roll, self.pitch, self.yaw = self._quaternion_to_euler(self.q)


# =============================================================================
# Filter Factory
# =============================================================================

FILTERS = {
    'raw': RawFilter,
    'complementary': ComplementaryFilter,
    'kalman': KalmanFilter,
    'madgwick': MadgwickFilter,
    'mahony': MahonyFilter,
    'eskf': ESKFFilter,
}

def create_filter(name):
    """Create a filter by name."""
    if name not in FILTERS:
        raise ValueError(f"Unknown filter: {name}. Available: {list(FILTERS.keys())}")
    return FILTERS[name]()


# =============================================================================
# Combined Plotter (Phone + Head modes)
# =============================================================================

class OrientationPlotter:
    """Real-time 3D orientation plotter with Phone/Head mode switching."""

    def __init__(self, data_queue, filter_change_queue, mode_change_queue):
        self.data_queue = data_queue
        self.filter_change_queue = filter_change_queue
        self.mode_change_queue = mode_change_queue
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.frame_count = 0
        self.fps = 0.0
        self.current_filter = "mahony"
        self.current_mode = "head"  # "phone" or "head"

        # Phone model vertices (simplified box)
        self.phone_vertices = np.array([
            [-0.4, -0.8, -0.05],
            [0.4, -0.8, -0.05],
            [0.4, 0.8, -0.05],
            [-0.4, 0.8, -0.05],
            [-0.4, -0.8, 0.05],
            [0.4, -0.8, 0.05],
            [0.4, 0.8, 0.05],
            [-0.4, 0.8, 0.05],
        ])

        self.phone_faces = [
            [0, 1, 2, 3],  # back
            [4, 5, 6, 7],  # front (screen)
            [0, 1, 5, 4],  # bottom
            [2, 3, 7, 6],  # top
            [0, 3, 7, 4],  # left
            [1, 2, 6, 5],  # right
        ]

        self.phone_colors = ['gray', 'lightblue', 'darkgray', 'darkgray', 'gray', 'gray']

        # Create simple head model with features
        self._create_simple_head()

        # Reference position flag
        self.show_reference = False

    def _create_simple_head(self):
        """Create a simple head model with nose, eyes, and ears."""
        # Head (ellipsoid approximation using latitude/longitude)
        self.head_verts = []
        self.head_faces_list = []

        # Generate ellipsoid head
        n_lat, n_lon = 12, 16
        a, b, c = 0.35, 0.45, 0.4  # width, height, depth

        for i in range(n_lat + 1):
            lat = math.pi * (-0.5 + float(i) / n_lat)
            for j in range(n_lon):
                lon = 2 * math.pi * float(j) / n_lon
                x = a * math.cos(lat) * math.cos(lon)
                y = b * math.sin(lat)
                z = c * math.cos(lat) * math.sin(lon)
                self.head_verts.append([x, y, z])

        # Create faces for the ellipsoid
        for i in range(n_lat):
            for j in range(n_lon):
                p1 = i * n_lon + j
                p2 = i * n_lon + (j + 1) % n_lon
                p3 = (i + 1) * n_lon + (j + 1) % n_lon
                p4 = (i + 1) * n_lon + j
                self.head_faces_list.append(([p1, p2, p3, p4], '#FFDAB9'))  # Skin tone

        head_offset = len(self.head_verts)

        # Nose (pyramid pointing forward in +Z direction)
        nose_verts = [
            [0, 0, 0.4],       # tip
            [-0.06, 0.05, 0.32],  # top left
            [0.06, 0.05, 0.32],   # top right
            [0.06, -0.08, 0.32],  # bottom right
            [-0.06, -0.08, 0.32], # bottom left
        ]
        self.head_verts.extend(nose_verts)
        n = head_offset
        self.head_faces_list.append(([n, n+1, n+2], '#DEB887'))  # top
        self.head_faces_list.append(([n, n+2, n+3], '#DEB887'))  # right
        self.head_faces_list.append(([n, n+3, n+4], '#DEB887'))  # bottom
        self.head_faces_list.append(([n, n+4, n+1], '#DEB887'))  # left
        self.head_faces_list.append(([n+1, n+2, n+3, n+4], '#FFDAB9'))  # base

        eye_offset = len(self.head_verts)

        # Left eye (small sphere-like shape)
        eye_radius = 0.045
        eye_x, eye_y, eye_z = -0.12, 0.08, 0.32
        eye_segments = 8
        # Eye center
        self.head_verts.append([eye_x, eye_y, eye_z + eye_radius])  # front
        for i in range(eye_segments):
            angle = 2 * math.pi * i / eye_segments
            self.head_verts.append([
                eye_x + eye_radius * 0.7 * math.cos(angle),
                eye_y + eye_radius * 0.7 * math.sin(angle),
                eye_z
            ])
        # Left eye faces
        le = eye_offset
        for i in range(eye_segments):
            next_i = (i + 1) % eye_segments
            self.head_faces_list.append(([le, le + 1 + i, le + 1 + next_i], 'white'))

        right_eye_offset = len(self.head_verts)

        # Right eye
        eye_x = 0.12
        self.head_verts.append([eye_x, eye_y, eye_z + eye_radius])
        for i in range(eye_segments):
            angle = 2 * math.pi * i / eye_segments
            self.head_verts.append([
                eye_x + eye_radius * 0.7 * math.cos(angle),
                eye_y + eye_radius * 0.7 * math.sin(angle),
                eye_z
            ])
        # Right eye faces
        re = right_eye_offset
        for i in range(eye_segments):
            next_i = (i + 1) % eye_segments
            self.head_faces_list.append(([re, re + 1 + i, re + 1 + next_i], 'white'))

        # Pupils
        pupil_offset = len(self.head_verts)
        pupil_r = 0.02
        # Left pupil
        self.head_verts.append([-0.12, 0.08, 0.37])
        self.head_verts.append([-0.12 - pupil_r, 0.08, 0.365])
        self.head_verts.append([-0.12, 0.08 + pupil_r, 0.365])
        self.head_verts.append([-0.12 + pupil_r, 0.08, 0.365])
        self.head_verts.append([-0.12, 0.08 - pupil_r, 0.365])
        lp = pupil_offset
        self.head_faces_list.append(([lp, lp+1, lp+2], 'black'))
        self.head_faces_list.append(([lp, lp+2, lp+3], 'black'))
        self.head_faces_list.append(([lp, lp+3, lp+4], 'black'))
        self.head_faces_list.append(([lp, lp+4, lp+1], 'black'))

        # Right pupil
        rp_offset = len(self.head_verts)
        self.head_verts.append([0.12, 0.08, 0.37])
        self.head_verts.append([0.12 - pupil_r, 0.08, 0.365])
        self.head_verts.append([0.12, 0.08 + pupil_r, 0.365])
        self.head_verts.append([0.12 + pupil_r, 0.08, 0.365])
        self.head_verts.append([0.12, 0.08 - pupil_r, 0.365])
        rp = rp_offset
        self.head_faces_list.append(([rp, rp+1, rp+2], 'black'))
        self.head_faces_list.append(([rp, rp+2, rp+3], 'black'))
        self.head_faces_list.append(([rp, rp+3, rp+4], 'black'))
        self.head_faces_list.append(([rp, rp+4, rp+1], 'black'))

        ear_offset = len(self.head_verts)

        # Left ear
        ear_verts = [
            [-0.35, 0.1, 0],    # outer top
            [-0.38, 0, 0],      # outer middle
            [-0.35, -0.1, 0],   # outer bottom
            [-0.32, -0.08, 0],  # inner bottom
            [-0.32, 0.08, 0],   # inner top
        ]
        self.head_verts.extend(ear_verts)
        le_ear = ear_offset
        self.head_faces_list.append(([le_ear, le_ear+1, le_ear+2, le_ear+3, le_ear+4], '#FFDAB9'))

        # Right ear
        right_ear_offset = len(self.head_verts)
        ear_verts_r = [
            [0.35, 0.1, 0],
            [0.38, 0, 0],
            [0.35, -0.1, 0],
            [0.32, -0.08, 0],
            [0.32, 0.08, 0],
        ]
        self.head_verts.extend(ear_verts_r)
        re_ear = right_ear_offset
        self.head_faces_list.append(([re_ear, re_ear+1, re_ear+2, re_ear+3, re_ear+4], '#FFDAB9'))

        # Convert to numpy array
        self.head_verts = np.array(self.head_verts)

    def rotation_matrix_phone(self, roll, pitch, yaw):
        """Rotation matrix for phone (Z-Y-X convention)."""
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)

        R = np.array([
            [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
            [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
            [-sp, cp*sr, cp*cr]
        ])
        return R

    def rotation_matrix_head(self, roll, pitch, yaw):
        """Rotation matrix for head (Y-X-Z convention)."""
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)

        R = np.array([
            [cy*cr - sy*sp*sr, -sy*cp, cy*sr + sy*sp*cr],
            [sy*cr + cy*sp*sr,  cy*cp, sy*sr - cy*sp*cr],
            [-cp*sr,            sp,    cp*cr]
        ])
        return R

    def run(self):
        fig = plt.figure(figsize=(14, 6))

        # 3D view
        ax1 = fig.add_subplot(131, projection='3d')

        # Info panel
        ax2 = fig.add_subplot(132)
        ax2.set_xlim([0, 10])
        ax2.set_ylim([0, 10])
        ax2.axis('off')

        text_elements = {
            'mode': ax2.text(0.5, 9.5, 'MODE: HEAD', fontsize=12, fontweight='bold', color='purple'),
            'roll': ax2.text(0.5, 8.0, 'Roll: 0.0°', fontsize=13, family='monospace'),
            'pitch': ax2.text(0.5, 6.5, 'Pitch: 0.0°', fontsize=13, family='monospace'),
            'yaw': ax2.text(0.5, 5.0, 'Yaw: 0.0°', fontsize=13, family='monospace'),
            'frames': ax2.text(0.5, 3.0, 'Frames: 0', fontsize=11, family='monospace'),
            'fps': ax2.text(0.5, 2.0, 'FPS: 0.0', fontsize=11, family='monospace'),
            'filter': ax2.text(0.5, 0.8, 'Filter: Mahony', fontsize=11, family='monospace', color='blue'),
            'status': ax2.text(0.5, -0.3, 'Waiting...', fontsize=10, color='gray'),
        }

        # Settings panel
        ax3 = fig.add_subplot(133)
        ax3.set_xlim([0, 10])
        ax3.set_ylim([0, 10])
        ax3.axis('off')
        ax3.set_title('Controls')

        # Mode toggle button
        btn_ax = plt.axes([0.72, 0.5, 0.18, 0.1])
        mode_btn = Button(btn_ax, 'Switch to PHONE', color='lightgreen', hovercolor='palegreen')

        # Reference position button
        ref_btn_ax = plt.axes([0.72, 0.35, 0.18, 0.1])
        ref_btn = Button(ref_btn_ax, 'Show Reference', color='lightyellow', hovercolor='khaki')

        def on_mode_toggle(event):
            if self.current_mode == "head":
                self.current_mode = "phone"
                mode_btn.label.set_text('Switch to HEAD')
                btn_ax.set_facecolor('lightskyblue')
            else:
                self.current_mode = "head"
                mode_btn.label.set_text('Switch to PHONE')
                btn_ax.set_facecolor('lightgreen')
            try:
                self.mode_change_queue.put_nowait(self.current_mode)
            except queue.Full:
                pass
            fig.canvas.draw_idle()

        def on_reference_toggle(event):
            self.show_reference = not self.show_reference
            if self.show_reference:
                ref_btn.label.set_text('Hide Reference')
                ref_btn_ax.set_facecolor('lightcoral')
            else:
                ref_btn.label.set_text('Show Reference')
                ref_btn_ax.set_facecolor('lightyellow')
            fig.canvas.draw_idle()

        mode_btn.on_clicked(on_mode_toggle)
        ref_btn.on_clicked(on_reference_toggle)

        def update(frame):
            while not self.data_queue.empty():
                try:
                    data = self.data_queue.get_nowait()
                    self.roll = data['roll']
                    self.pitch = data['pitch']
                    self.yaw = data['yaw']
                    self.frame_count = data['frame_count']
                    self.fps = data['fps']
                    self.current_filter = data.get('filter', self.current_filter)
                    if 'mode' in data:
                        self.current_mode = data['mode']
                except queue.Empty:
                    break

            ax1.clear()

            if self.current_mode == "head":
                # Head mode
                ax1.set_xlim([-1, 1])
                ax1.set_ylim([-1, 1])
                ax1.set_zlim([-1, 1])
                ax1.set_xlabel('X (Right)')
                ax1.set_ylabel('Y (Up)')
                ax1.set_zlabel('Z (Forward)')
                ax1.set_title('Head Orientation')
                ax1.view_init(elev=20, azim=-60)

                R = self.rotation_matrix_head(
                    math.radians(self.roll),
                    math.radians(self.pitch),
                    math.radians(self.yaw)
                )

                # Draw reference head (neutral forward position) if enabled
                if self.show_reference:
                    R_ref = np.eye(3)  # Identity matrix = no rotation
                    for face_data in self.head_faces_list:
                        face, color = face_data
                        try:
                            face_verts = [self.head_verts[face]]
                            poly = Poly3DCollection(face_verts, alpha=0.2)
                            poly.set_facecolor('gray')
                            poly.set_edgecolor('lightgray')
                            poly.set_linewidth(0.2)
                            ax1.add_collection3d(poly)
                        except (IndexError, ValueError):
                            pass

                # Draw current head orientation
                rotated = np.dot(self.head_verts, R.T)
                for face_data in self.head_faces_list:
                    face, color = face_data
                    try:
                        face_verts = [rotated[face]]
                        poly = Poly3DCollection(face_verts, alpha=0.85)
                        poly.set_facecolor(color)
                        poly.set_edgecolor('#8B7355')
                        poly.set_linewidth(0.3)
                        ax1.add_collection3d(poly)
                    except (IndexError, ValueError):
                        pass

                # Update labels for head mode
                roll_desc = "left" if self.roll > 0 else "right" if self.roll < 0 else "center"
                pitch_desc = "down" if self.pitch > 0 else "up" if self.pitch < 0 else "level"
                yaw_desc = "left" if self.yaw > 0 else "right" if self.yaw < 0 else "center"
                text_elements['mode'].set_text('MODE: HEAD')
                text_elements['mode'].set_color('green')
                text_elements['roll'].set_text(f'Roll (Tilt {roll_desc}): {self.roll:+7.2f}°')
                text_elements['pitch'].set_text(f'Pitch (Look {pitch_desc}): {self.pitch:+7.2f}°')
                text_elements['yaw'].set_text(f'Yaw (Turn {yaw_desc}): {self.yaw:+7.2f}°')

            else:
                # Phone mode
                ax1.set_xlim([-1.5, 1.5])
                ax1.set_ylim([-1.5, 1.5])
                ax1.set_zlim([-1.5, 1.5])
                ax1.set_xlabel('X')
                ax1.set_ylabel('Y')
                ax1.set_zlabel('Z')
                ax1.set_title('Phone Orientation')

                R = self.rotation_matrix_phone(
                    math.radians(self.roll),
                    math.radians(self.pitch),
                    math.radians(self.yaw)
                )
                rotated = np.dot(self.phone_vertices, R.T)

                for i, face in enumerate(self.phone_faces):
                    verts = [rotated[face]]
                    poly = Poly3DCollection(verts, alpha=0.8)
                    poly.set_facecolor(self.phone_colors[i])
                    poly.set_edgecolor('black')
                    ax1.add_collection3d(poly)

                text_elements['mode'].set_text('MODE: PHONE')
                text_elements['mode'].set_color('blue')
                text_elements['roll'].set_text(f'Roll:  {self.roll:+7.2f}°')
                text_elements['pitch'].set_text(f'Pitch: {self.pitch:+7.2f}°')
                text_elements['yaw'].set_text(f'Yaw:   {self.yaw:+7.2f}°')

            # Draw coordinate axes with Yaw/Pitch/Roll labels
            origin = np.array([0, 0, 0])
            axis_len = 0.6 if self.current_mode == "head" else 0.7

            # Body-fixed axes (rotate with the object)
            x_axis = np.dot(np.array([axis_len, 0, 0]), R.T)
            y_axis = np.dot(np.array([0, axis_len, 0]), R.T)
            z_axis = np.dot(np.array([0, 0, axis_len]), R.T)

            # Draw axes arrows
            ax1.quiver(*origin, *x_axis, color='red', arrow_length_ratio=0.1, linewidth=2.5)
            ax1.quiver(*origin, *y_axis, color='green', arrow_length_ratio=0.1, linewidth=2.5)
            ax1.quiver(*origin, *z_axis, color='blue', arrow_length_ratio=0.1, linewidth=2.5)

            # Add axis labels at arrow tips
            label_offset = 1.15
            ax1.text(x_axis[0]*label_offset, x_axis[1]*label_offset, x_axis[2]*label_offset,
                    'X (Pitch)', color='red', fontsize=9, fontweight='bold')
            ax1.text(y_axis[0]*label_offset, y_axis[1]*label_offset, y_axis[2]*label_offset,
                    'Y (Yaw)', color='green', fontsize=9, fontweight='bold')
            ax1.text(z_axis[0]*label_offset, z_axis[1]*label_offset, z_axis[2]*label_offset,
                    'Z (Roll)', color='blue', fontsize=9, fontweight='bold')

            # Draw rotation arcs around each axis to show rotation direction
            arc_radius = 0.25
            arc_segments = 20

            # Pitch arc (around X axis) - in YZ plane
            pitch_arc = []
            for i in range(arc_segments):
                angle = math.pi * 0.3 * (i / arc_segments - 0.5)
                y = arc_radius * math.cos(angle)
                z = arc_radius * math.sin(angle)
                pt = np.dot(np.array([0.15, y, z]), R.T)
                pitch_arc.append(pt)
            pitch_arc = np.array(pitch_arc)
            ax1.plot(pitch_arc[:, 0], pitch_arc[:, 1], pitch_arc[:, 2], 'r-', linewidth=1.5, alpha=0.7)
            # Arrow head for pitch
            ax1.quiver(pitch_arc[-2, 0], pitch_arc[-2, 1], pitch_arc[-2, 2],
                      pitch_arc[-1, 0] - pitch_arc[-2, 0],
                      pitch_arc[-1, 1] - pitch_arc[-2, 1],
                      pitch_arc[-1, 2] - pitch_arc[-2, 2],
                      color='red', arrow_length_ratio=0.8, linewidth=1.5)

            # Yaw arc (around Y axis) - in XZ plane
            yaw_arc = []
            for i in range(arc_segments):
                angle = math.pi * 0.3 * (i / arc_segments - 0.5)
                x = arc_radius * math.cos(angle)
                z = arc_radius * math.sin(angle)
                pt = np.dot(np.array([x, 0.15, z]), R.T)
                yaw_arc.append(pt)
            yaw_arc = np.array(yaw_arc)
            ax1.plot(yaw_arc[:, 0], yaw_arc[:, 1], yaw_arc[:, 2], 'g-', linewidth=1.5, alpha=0.7)
            # Arrow head for yaw
            ax1.quiver(yaw_arc[-2, 0], yaw_arc[-2, 1], yaw_arc[-2, 2],
                      yaw_arc[-1, 0] - yaw_arc[-2, 0],
                      yaw_arc[-1, 1] - yaw_arc[-2, 1],
                      yaw_arc[-1, 2] - yaw_arc[-2, 2],
                      color='green', arrow_length_ratio=0.8, linewidth=1.5)

            # Roll arc (around Z axis) - in XY plane
            roll_arc = []
            for i in range(arc_segments):
                angle = math.pi * 0.3 * (i / arc_segments - 0.5)
                x = arc_radius * math.cos(angle)
                y = arc_radius * math.sin(angle)
                pt = np.dot(np.array([x, y, 0.15]), R.T)
                roll_arc.append(pt)
            roll_arc = np.array(roll_arc)
            ax1.plot(roll_arc[:, 0], roll_arc[:, 1], roll_arc[:, 2], 'b-', linewidth=1.5, alpha=0.7)
            # Arrow head for roll
            ax1.quiver(roll_arc[-2, 0], roll_arc[-2, 1], roll_arc[-2, 2],
                      roll_arc[-1, 0] - roll_arc[-2, 0],
                      roll_arc[-1, 1] - roll_arc[-2, 1],
                      roll_arc[-1, 2] - roll_arc[-2, 2],
                      color='blue', arrow_length_ratio=0.8, linewidth=1.5)

            # Draw fixed world reference axes (faint, in corner)
            ref_origin = np.array([-0.8, -0.8, -0.8])
            ref_len = 0.2
            ax1.quiver(*ref_origin, ref_len, 0, 0, color='red', alpha=0.3, arrow_length_ratio=0.2)
            ax1.quiver(*ref_origin, 0, ref_len, 0, color='green', alpha=0.3, arrow_length_ratio=0.2)
            ax1.quiver(*ref_origin, 0, 0, ref_len, color='blue', alpha=0.3, arrow_length_ratio=0.2)
            ax1.text(ref_origin[0], ref_origin[1] - 0.1, ref_origin[2], 'World', fontsize=7, color='gray')

            text_elements['frames'].set_text(f'Frames: {self.frame_count}')
            text_elements['fps'].set_text(f'FPS: {self.fps:.1f}')
            text_elements['filter'].set_text(f'Filter: {self.current_filter}')

            if self.frame_count > 0:
                text_elements['status'].set_text('Receiving data...')
                text_elements['status'].set_color('green')

            return []

        ani = animation.FuncAnimation(fig, update, interval=50, blit=False, cache_frame_data=False)
        fig.subplots_adjust(left=0.05, right=0.95, wspace=0.3)
        plt.show()


# =============================================================================
# WebSocket Server
# =============================================================================

class WebSocketServer:
    def __init__(self, host, port, data_queue, filter_change_queue, mode_change_queue, initial_filter):
        self.host = host
        self.port = port
        self.data_queue = data_queue
        self.filter_change_queue = filter_change_queue
        self.mode_change_queue = mode_change_queue
        self.current_filter_name = initial_filter
        self.filter = create_filter(initial_filter)
        self.current_mode = "head"  # "phone" or "head"
        self.frame_count = 0
        self.start_time = None
        self.transformer = CoordinateTransformer()

    async def handle_client(self, websocket):
        client_addr = websocket.remote_address
        print(f"\n[{datetime.now().strftime('%H:%M:%S')}] Client connected from {client_addr}")
        print(f"Using filter: {self.current_filter_name}")
        print(f"Mode: {self.current_mode.upper()}")

        self.frame_count = 0
        self.start_time = datetime.now()
        self.filter.reset()

        try:
            async for message in websocket:
                # Check for filter change
                try:
                    new_filter = self.filter_change_queue.get_nowait()
                    if new_filter != self.current_filter_name:
                        self.current_filter_name = new_filter
                        self.filter = create_filter(new_filter)
                        print(f"\n[Filter changed to: {new_filter}]")
                except queue.Empty:
                    pass

                # Check for mode change
                try:
                    new_mode = self.mode_change_queue.get_nowait()
                    if new_mode != self.current_mode:
                        self.current_mode = new_mode
                        self.filter.reset()
                        print(f"\n[Mode changed to: {new_mode.upper()}]")
                except queue.Empty:
                    pass

                try:
                    data = json.loads(message)
                    msg_type = data.get('type', '')

                    if msg_type == 'heartbeat':
                        continue
                    elif msg_type == 'imu_data':
                        self.frame_count += 1

                        if self.current_mode == "head":
                            proc_acc, proc_gyro, proc_mag = self.transformer.transform_sensor_data(
                                data['accelerometer'],
                                data['gyroscope'],
                                data['magnetometer']
                            )
                        else:
                            proc_acc = data['accelerometer']
                            proc_gyro = data['gyroscope']
                            proc_mag = data['magnetometer']

                        self.filter.update(
                            proc_acc, proc_gyro, proc_mag,
                            data['timestamp']
                        )

                        roll, pitch, yaw = self.filter.get_orientation_degrees()

                        if self.current_mode == "head":
                            head_roll, head_pitch, head_yaw = self.transformer.transform_orientation(
                                math.radians(roll),
                                math.radians(pitch),
                                math.radians(yaw)
                            )
                            roll = math.degrees(head_roll)
                            pitch = math.degrees(head_pitch)
                            yaw = math.degrees(head_yaw)

                        elapsed = (datetime.now() - self.start_time).total_seconds()
                        fps = self.frame_count / elapsed if elapsed > 0 else 0

                        plot_data = {
                            'roll': roll, 'pitch': pitch, 'yaw': yaw,
                            'frame_count': self.frame_count, 'fps': fps,
                            'filter': self.current_filter_name,
                            'mode': self.current_mode,
                        }

                        try:
                            self.data_queue.put_nowait(plot_data)
                        except queue.Full:
                            pass

                        if self.frame_count % 20 == 0:
                            mode_str = "HEAD " if self.current_mode == "head" else "PHONE"
                            print(f"\r[{mode_str}|{self.current_filter_name:12}] Frame {self.frame_count:6d} | "
                                  f"R: {roll:+7.2f}° | P: {pitch:+7.2f}° | "
                                  f"Y: {yaw:+7.2f}° | FPS: {fps:5.1f}", end='', flush=True)

                except json.JSONDecodeError as e:
                    print(f"\nJSON decode error: {e}")

        except websockets.exceptions.ConnectionClosed as e:
            print(f"\n[{datetime.now().strftime('%H:%M:%S')}] Client disconnected")
        except Exception as e:
            print(f"\nError: {e}")
        finally:
            elapsed = (datetime.now() - self.start_time).total_seconds() if self.start_time else 0
            fps = self.frame_count / elapsed if elapsed > 0 else 0
            print(f"\n--- Session: {self.frame_count} frames in {elapsed:.1f}s ({fps:.1f} FPS) ---")

    async def start(self):
        connect_ip, all_ips = get_connect_ip(self.port)

        print("=" * 65)
        print("     IMU WebSocket Server - Phone/Head Tracking")
        print("=" * 65)
        print(f"  Port: {self.port}")
        print(f"  Filter: {self.current_filter_name}")
        print(f"  Mode: {self.current_mode.upper()}")
        print("-" * 65)
        print("  >>> Connect your phone to:")
        print(f"  >>> ws://{connect_ip}:{self.port}")
        print("-" * 65)
        if len(all_ips) > 1:
            print("  All detected IPs:")
            for label, ip in all_ips.items():
                marker = " <-- recommended" if ip == connect_ip else ""
                print(f"    {label:12}: ws://{ip}:{self.port}{marker}")
            print("-" * 65)
        print("Modes:")
        print("  PHONE - Raw phone orientation")
        print("  HEAD  - Transformed for head mounting:")
        print("          (Screen OUT, USB RIGHT)")
        print("-" * 65)
        print("Available Filters:")
        for name, cls in FILTERS.items():
            print(f"  - {name:15} : {cls.name}")
        print("-" * 65)
        print("Use GUI button to switch between PHONE/HEAD modes")
        print("=" * 65)

        async with websockets.serve(self.handle_client, self.host, self.port):
            await asyncio.Future()


def get_connect_ip(port):
    """Auto-detect the best IP for phone to connect to."""
    ips = {}

    # 1) Try to get Windows host IP via cmd.exe (works in WSL2)
    try:
        result = subprocess.run(
            ['cmd.exe', '/c', 'ipconfig'],
            capture_output=True, text=True, timeout=5
        )
        output = result.stdout
        # Parse adapter blocks: find WiFi or Ethernet with a 192.168.x.x / 10.x.x.x IP
        current_adapter = ""
        for line in output.splitlines():
            line = line.strip()
            if line and not line.startswith(' ') and ':' in line:
                current_adapter = line
            match = re.search(r'IPv4.*?:\s*([\d.]+)', line)
            if match:
                ip = match.group(1)
                if ip.startswith('172.') and '.192.' in ip:
                    # WSL vEthernet — skip
                    continue
                if ip.startswith('127.'):
                    continue
                adapter_lower = current_adapter.lower()
                if 'wi-fi' in adapter_lower or 'wifi' in adapter_lower or 'wireless' in adapter_lower:
                    ips['wifi'] = ip
                elif 'ethernet' in adapter_lower and 'vethernet' not in adapter_lower:
                    ips['ethernet'] = ip
                elif 'tailscale' in adapter_lower:
                    ips['tailscale'] = ip
                else:
                    ips.setdefault('other', ip)
    except Exception:
        pass

    # 2) Fallback: get local machine IPs
    if not ips:
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(('8.8.8.8', 80))
            ips['local'] = s.getsockname()[0]
            s.close()
        except Exception:
            ips['local'] = '127.0.0.1'

    # Pick best: WiFi > Ethernet > other > tailscale > local
    for key in ['wifi', 'ethernet', 'other', 'tailscale', 'local']:
        if key in ips:
            return ips[key], ips

    return '127.0.0.1', ips


def run_websocket_server(host, port, data_queue, filter_change_queue, mode_change_queue, initial_filter):
    asyncio.run(WebSocketServer(host, port, data_queue, filter_change_queue, mode_change_queue, initial_filter).start())


def main():
    parser = argparse.ArgumentParser(
        description="IMU WebSocket server with Phone/Head mode switching"
    )
    parser.add_argument("--host", type=str, default="0.0.0.0", help="Host (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8765, help="Port (default: 8765)")
    parser.add_argument("--filter", type=str, default="mahony",
                        choices=list(FILTERS.keys()),
                        help="Initial filter (default: mahony)")
    args = parser.parse_args()

    data_queue = queue.Queue(maxsize=100)
    filter_change_queue = queue.Queue(maxsize=10)
    mode_change_queue = queue.Queue(maxsize=10)

    server_thread = threading.Thread(
        target=run_websocket_server,
        args=(args.host, args.port, data_queue, filter_change_queue, mode_change_queue, args.filter),
        daemon=True
    )
    server_thread.start()

    plotter = OrientationPlotter(data_queue, filter_change_queue, mode_change_queue)
    plotter.run()


if __name__ == "__main__":
    main()
