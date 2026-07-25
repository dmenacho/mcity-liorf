#!/usr/bin/env python3
"""Convert a ROS 2 bag (sqlite3 or MCAP storage) to a ROS 1 .bag file, so it can
be used with this repo's ROS 1 / Kinetic pipeline (filter_bag.py, liorf itself,
bag_package_report.py, etc.).

Uses the `rosbags` library (pure Python, no ROS install required -- pip install
rosbags), which re-serializes every message field-for-field between ROS1/ROS2
message formats. For all the standard message types this project uses
(sensor_msgs/PointCloud2, sensor_msgs/Imu, sensor_msgs/NavSatFix, nav_msgs/Odometry,
tf2_msgs/TFMessage) this is lossless -- see docs/methodology.md for the full
topic-equivalence notes. What does NOT carry over is ROS2-only plumbing that
isn't sensor data anyway: QoS profiles, /parameter_events, lifecycle events.

Usage:
    python3 convert_ros2_to_ros1.py <ros2_bag_dir> <out.bag>

<ros2_bag_dir> is the directory containing metadata.yaml + the .mcap/.db3 file
(NOT the .mcap file itself -- point this at its parent directory).

Run this on the host or anywhere with a modern Python (3.8+); it does NOT need
to run inside the ROS Kinetic container, since rosbags has no ROS runtime
dependency at all.
"""
import subprocess
import sys
from pathlib import Path


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        sys.exit(1)

    src = Path(sys.argv[1])
    dst = Path(sys.argv[2])

    if not src.is_dir():
        print('error: %s is not a directory (point this at the ROS2 bag '
              'directory containing metadata.yaml, not the .mcap file itself)' % src)
        sys.exit(1)
    if not (src / 'metadata.yaml').exists():
        print('warning: %s has no metadata.yaml -- is this really a ROS2 bag directory?' % src)

    if dst.exists():
        print('error: destination %s already exists, refusing to overwrite' % dst)
        sys.exit(1)

    cmd = ['rosbags-convert', '--src', str(src), '--dst', str(dst)]
    print('running:', ' '.join(cmd))
    subprocess.run(cmd, check=True)
    print('wrote', dst)


if __name__ == '__main__':
    main()
