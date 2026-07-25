#!/usr/bin/env python
"""Build a single ROS bag for visual inspection (e.g. in Foxglove) containing the
SLAM global map and trajectory transformed into the GPS reference frame, plus the
GPS trajectory itself -- all in the same frame so they can be overlaid directly.

The transform applied to every point (map and trajectory alike) is:
  1. x' = -x, y' = y, z' = -z          (empirically-validated mirror/flip, see
                                         docs/methodology.md)
  2. rotate (x', y') by theta about Z   (theta = the straight-segment-average
                                         rotation from straight_segment_alignment.py,
                                         NOT a global least-squares fit -- see
                                         docs/methodology.md for why)

Usage:
    python build_aligned_viz_bag.py <label> <pcd_dir> <bag.bag> <theta_deg> <out.bag>

<pcd_dir> must contain GlobalMap.pcd and trajectory.pcd (liorf's save_map output).
<bag.bag> is the original source bag (used only to read GPS fixes for reference).
<theta_deg> is the straight-segment-average rotation for this bag/run (get it by
running straight_segment_alignment.py first).
"""
import sys, math, time
sys.path.insert(0, '/root/output')  # adjust to wherever pcd_to_bag.py lives
import numpy as np
import rospy, rosbag
from sensor_msgs.msg import PointField
from sensor_msgs import point_cloud2

# GPS/NavSatFix ground-truth topic -- see the matching constant in bag_package_report.py.
# mcity rig (mavros): '/mavros/global_position/raw/fix'
# parking-lot-and-lurie rig (Fixposition): '/fixposition/odometry_llh'
GPS_TOPIC = '/fixposition/odometry_llh'
from pcd_to_bag import read_pcd

R_EARTH = 6378137.0


def transform_points(points, xi, yi, zi, theta_deg):
    arr = np.array(points, dtype=np.float64)
    x, y, z = arr[:, xi].copy(), arr[:, yi].copy(), arr[:, zi].copy()
    xp, yp, zp = -x, y, -z
    th = math.radians(theta_deg)
    c, s = math.cos(th), math.sin(th)
    arr[:, xi] = c * xp - s * yp
    arr[:, yi] = s * xp + c * yp
    arr[:, zi] = zp
    return [tuple(row) for row in arr]


def main():
    label = sys.argv[1]
    pcd_dir = sys.argv[2].rstrip('/')
    bagpath = sys.argv[3]
    theta_deg = float(sys.argv[4])
    out_bag_path = sys.argv[5]

    stamp = rospy.Time.from_sec(time.time())
    out_bag = rosbag.Bag(out_bag_path, 'w')

    fields, points = read_pcd(pcd_dir + '/GlobalMap.pcd')
    names = [f.name for f in fields]
    xi, yi, zi = names.index('x'), names.index('y'), names.index('z')
    points_t = transform_points(points, xi, yi, zi, theta_deg)
    cloud_msg = point_cloud2.create_cloud(rospy.Header(frame_id='map', stamp=stamp), fields, points_t)
    out_bag.write('/global_map', cloud_msg, t=stamp)
    print('%s: map pts=%d' % (label, len(points_t)))

    fields2, points2 = read_pcd(pcd_dir + '/trajectory.pcd')
    names2 = [f.name for f in fields2]
    xi2, yi2, zi2 = names2.index('x'), names2.index('y'), names2.index('z')
    points2_t = transform_points(points2, xi2, yi2, zi2, theta_deg)
    traj_msg = point_cloud2.create_cloud(rospy.Header(frame_id='map', stamp=stamp), fields2, points2_t)
    out_bag.write('/trajectory', traj_msg, t=stamp)

    src = rosbag.Bag(bagpath)
    t0b, t1b = src.get_start_time(), src.get_end_time()
    src.close()
    gsrc = rosbag.Bag(bagpath)
    fixes = []
    for topic, msg, t in gsrc.read_messages(topics=[GPS_TOPIC],
                                             start_time=rospy.Time.from_sec(t0b),
                                             end_time=rospy.Time.from_sec(t1b)):
        fixes.append((t.to_sec(), msg.latitude, msg.longitude, msg.altitude))
    gsrc.close()
    lat0, lon0, alt0 = fixes[0][1], fixes[0][2], fixes[0][3]
    gps_points = []
    for i, (t, lat, lon, alt) in enumerate(fixes):
        x = math.radians(lon - lon0) * R_EARTH * math.cos(math.radians(lat0))
        y = math.radians(lat - lat0) * R_EARTH
        z = alt - alt0
        gps_points.append((x, y, z, float(i)))
    gps_fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    gps_msg = point_cloud2.create_cloud(rospy.Header(frame_id='map', stamp=stamp), gps_fields, gps_points)
    out_bag.write('/gps_trajectory', gps_msg, t=stamp)
    out_bag.close()
    print('%s: wrote %s with %d map pts, %d traj pts, %d gps pts' % (
        label, out_bag_path, len(points_t), len(points2_t), len(gps_points)))


if __name__ == '__main__':
    main()
