"""
IMU to Head Position Mapping

This module processes IMU data (gyroscope and accelerometer) to compute
head orientation (roll, pitch, yaw) over time.

Extracted from head.py - Contains only the IMU mapping functionality.
"""

import numpy as np
from scipy.spatial.transform import Rotation


def process_imu_to_orientation(imu_csv_path):
    """
    Process IMU data from CSV file to get head orientation over time.

    This is the main pipeline that:
    1. Loads gyroscope and accelerometer data
    2. Removes outlier timestamps
    3. Synchronizes gyro and accelerometer data
    4. Detects and trims abnormal frames
    5. Applies Extended Kalman Filter to compute orientation

    Args:
        imu_csv_path: Path to CSV file containing IMU data

    Returns:
        time_sec: Array of timestamps in seconds
        roll: Array of roll angles in degrees
        pitch: Array of pitch angles in degrees
        yaw: Array of yaw angles in degrees

    Raises:
        ValueError: If no IMU data is found in the file

    Note:
        Requires the following functions from visualize_head_position module:
        - load_imu_data()
        - remove_outlier_timestamps()
        - sync_imu_data()
        - detect_abnormal_frames()
        - trim_imu_data()
        - ekf_orientation_filter()
    """
    from visualize_head_position import (
        load_imu_data, sync_imu_data, remove_outlier_timestamps,
        detect_abnormal_frames, trim_imu_data, ekf_orientation_filter
    )

    # Load IMU data (gyroscope and accelerometer)
    gyro_data, acc_data = load_imu_data(imu_csv_path)

    if len(gyro_data) == 0 or len(acc_data) == 0:
        raise ValueError("No IMU data found in file")

    # Remove outlier timestamps
    gyro_data, acc_data = remove_outlier_timestamps(gyro_data, acc_data, verbose=False)

    # Synchronize gyro and accelerometer data
    imu_data = sync_imu_data(gyro_data, acc_data)

    # Detect abnormal frames at start/end
    valid_start, valid_end, _ = detect_abnormal_frames(imu_data, verbose=False)

    # Trim to valid data range
    imu_data = trim_imu_data(imu_data, valid_start, valid_end)

    # Apply Extended Kalman Filter to get orientation (roll, pitch, yaw)
    time_sec, roll, pitch, yaw = ekf_orientation_filter(imu_data)

    print(f"IMU data processed: {len(time_sec)} samples, duration: {time_sec[-1]:.2f}s")

    return time_sec, roll, pitch, yaw


def get_orientation_at_time(time_sec, roll, pitch, yaw, target_time):
    """
    Get head orientation at a specific time using nearest neighbor interpolation.

    Args:
        time_sec: Array of timestamps from IMU processing
        roll: Array of roll angles in degrees
        pitch: Array of pitch angles in degrees
        yaw: Array of yaw angles in degrees
        target_time: Time in seconds to get orientation for

    Returns:
        tuple: (current_roll, current_pitch, current_yaw) - Orientation angles at target time in degrees
    """
    # Find nearest IMU sample to target time
    imu_idx = np.argmin(np.abs(time_sec - target_time))

    current_roll = roll[imu_idx]
    current_pitch = pitch[imu_idx]
    current_yaw = yaw[imu_idx]

    return current_roll, current_pitch, current_yaw


def euler_to_rotation_matrix(roll, pitch, yaw):
    """
    Convert Euler angles (roll, pitch, yaw) to a 3D rotation matrix.

    Uses the 'xyz' rotation order (intrinsic rotations).

    Args:
        roll: Roll angle in degrees (rotation around X-axis)
        pitch: Pitch angle in degrees (rotation around Y-axis)
        yaw: Yaw angle in degrees (rotation around Z-axis)

    Returns:
        numpy.ndarray: 3x3 rotation matrix
    """
    r = Rotation.from_euler('xyz', [roll, pitch, yaw], degrees=True)
    return r.as_matrix()


def get_head_direction_vectors(roll, pitch, yaw):
    """
    Get the head coordinate system direction vectors from orientation angles.

    Args:
        roll: Roll angle in degrees
        pitch: Pitch angle in degrees
        yaw: Yaw angle in degrees

    Returns:
        dict: Dictionary containing:
            - 'forward': Forward direction vector (X-axis, red)
            - 'left': Left direction vector (Y-axis, green)
            - 'up': Up direction vector (Z-axis, blue)
            - 'nose': Nose direction vector (orange marker)
    """
    # Get rotation matrix
    R = euler_to_rotation_matrix(roll, pitch, yaw)

    # Extract direction vectors from rotation matrix columns
    forward = R[:, 0]  # X-axis (forward direction)
    left = R[:, 1]     # Y-axis (left direction)
    up = R[:, 2]       # Z-axis (up direction)

    # Nose direction (forward with slight offset)
    nose = R @ np.array([0.8, 0, 0])

    return {
        'forward': forward,
        'left': left,
        'up': up,
        'nose': nose
    }


def sync_imu_with_video(time_sec, roll, pitch, yaw, video_fps, num_video_frames):
    """
    Synchronize IMU orientation data with video frames.

    For each video frame, finds the closest IMU sample.

    Args:
        time_sec: Array of IMU timestamps in seconds
        roll: Array of roll angles in degrees
        pitch: Array of pitch angles in degrees
        yaw: Array of yaw angles in degrees
        video_fps: Video frames per second
        num_video_frames: Total number of video frames

    Returns:
        tuple: (frame_rolls, frame_pitches, frame_yaws) - Arrays of orientation for each video frame
    """
    frame_rolls = np.zeros(num_video_frames)
    frame_pitches = np.zeros(num_video_frames)
    frame_yaws = np.zeros(num_video_frames)

    for frame_idx in range(num_video_frames):
        current_time = frame_idx / video_fps
        r, p, y = get_orientation_at_time(time_sec, roll, pitch, yaw, current_time)
        frame_rolls[frame_idx] = r
        frame_pitches[frame_idx] = p
        frame_yaws[frame_idx] = y

    return frame_rolls, frame_pitches, frame_yaws


# Example usage and testing
if __name__ == "__main__":
    import sys
    import os

    # Example 1: Process IMU data from CSV file
    print("=== IMU to Head Position Mapping ===\n")

    # Check if IMU CSV file path is provided
    if len(sys.argv) > 1:
        imu_csv = sys.argv[1]
    else:
        # Default path (adjust as needed)
        script_dir = os.path.dirname(os.path.abspath(__file__))
        data_dir = os.path.join(script_dir, "data")
        # List available CSV files
        if os.path.exists(data_dir):
            csv_files = [f for f in os.listdir(data_dir) if f.endswith('.csv')]
            if csv_files:
                imu_csv = os.path.join(data_dir, csv_files[0])
                print(f"Using default IMU file: {csv_files[0]}")
            else:
                print("No CSV files found in data directory.")
                print("Usage: python imu_head_mapping.py <path_to_imu_csv>")
                sys.exit(1)
        else:
            print("Data directory not found.")
            print("Usage: python imu_head_mapping.py <path_to_imu_csv>")
            sys.exit(1)

    if not os.path.exists(imu_csv):
        print(f"Error: File not found: {imu_csv}")
        sys.exit(1)

    print(f"Processing: {os.path.basename(imu_csv)}\n")

    try:
        # Process IMU data to get orientation over time
        time_sec, roll, pitch, yaw = process_imu_to_orientation(imu_csv)

        print(f"\n=== IMU Data Summary ===")
        print(f"Total samples: {len(time_sec)}")
        print(f"Duration: {time_sec[-1]:.2f} seconds")
        print(f"Sampling rate: {len(time_sec) / time_sec[-1]:.1f} Hz")

        print(f"\n=== Orientation Range ===")
        print(f"Roll:  {np.min(roll):.1f}° to {np.max(roll):.1f}°")
        print(f"Pitch: {np.min(pitch):.1f}° to {np.max(pitch):.1f}°")
        print(f"Yaw:   {np.min(yaw):.1f}° to {np.max(yaw):.1f}°")

        # Example 2: Get orientation at specific time
        print(f"\n=== Example: Get orientation at t=5.0s ===")
        target_time = min(5.0, time_sec[-1])
        r, p, y = get_orientation_at_time(time_sec, roll, pitch, yaw, target_time)
        print(f"Time: {target_time:.2f}s")
        print(f"  Roll:  {r:.1f}°")
        print(f"  Pitch: {p:.1f}°")
        print(f"  Yaw:   {y:.1f}°")

        # Example 3: Get rotation matrix
        print(f"\n=== Rotation Matrix at t={target_time:.2f}s ===")
        R = euler_to_rotation_matrix(r, p, y)
        print(R)

        # Example 4: Get head direction vectors
        print(f"\n=== Head Direction Vectors ===")
        directions = get_head_direction_vectors(r, p, y)
        print(f"Forward (X): {directions['forward']}")
        print(f"Left (Y):    {directions['left']}")
        print(f"Up (Z):      {directions['up']}")
        print(f"Nose:        {directions['nose']}")

    except ImportError as e:
        print(f"\nError: Missing required module 'visualize_head_position'")
        print(f"Details: {e}")
        print("\nThis module requires the following functions from visualize_head_position.py:")
        print("  - load_imu_data()")
        print("  - remove_outlier_timestamps()")
        print("  - sync_imu_data()")
        print("  - detect_abnormal_frames()")
        print("  - trim_imu_data()")
        print("  - ekf_orientation_filter()")
        print("\nPlease ensure visualize_head_position.py is in the same directory.")
    except Exception as e:
        print(f"\nError processing IMU data: {e}")
        import traceback
        traceback.print_exc()
