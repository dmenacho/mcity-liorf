#!/usr/bin/env python
"""Copy an entire bag (all topics, for video/visualization purposes) for a time window,
passing every topic through unchanged EXCEPT the lidar point cloud, which has the
vehicle self-return points removed. No IMU filtering here -- just the point cloud fix,
for visual QA of the self-return removal in Foxglove."""
import sys
import numpy as np
import rospy, rosbag
from sensor_msgs.msg import PointCloud2, PointField

CLOUD_TOPIC = '/lidar_front/os_cloud_node/points'

PF_DTYPE = {
    PointField.FLOAT32: 'f4', PointField.FLOAT64: 'f8',
    PointField.UINT8: 'u1', PointField.UINT16: 'u2', PointField.UINT32: 'u4',
    PointField.INT8: 'i1', PointField.INT16: 'i2', PointField.INT32: 'i4',
}

def cloud_to_structured(msg):
    names = [f.name for f in msg.fields]
    offsets = [f.offset for f in msg.fields]
    dtypes = [PF_DTYPE[f.datatype] for f in msg.fields]
    dt = np.dtype({'names': names, 'formats': dtypes, 'offsets': offsets, 'itemsize': msg.point_step})
    arr = np.frombuffer(msg.data, dtype=dt)
    return arr

def structured_to_cloud(arr, fields, header, point_step):
    new_msg = PointCloud2()
    new_msg.header = header
    new_msg.height = 1
    new_msg.width = len(arr)
    new_msg.fields = fields
    new_msg.is_bigendian = False
    new_msg.point_step = point_step
    new_msg.row_step = point_step * len(arr)
    new_msg.is_dense = True
    new_msg.data = arr.tobytes()
    return new_msg

# arc-segment exclusion: a partial cylindrical shell (constant height, radius 1.8-3.0m) restricted
# to azimuth 155-205deg -- the confirmed, whole-run-consistent extent of the rear-bracket self-return,
# refined from the full-360 cylinder (which also removed real environment at other azimuths).
CYLINDER_INNER_RADIUS_M = 1.8
CYLINDER_OUTER_RADIUS_M = 3.0
ARC_AZIMUTH_DEG = (145.0, 215.0)  # widened +/-10deg margin, some residual noise remained at 155-205

def filter_cloud_scan(msg, range_thresh_mm=2000.0, az_bands_deg=((359.0, 361.0), (150.0, 210.0))):
    arr = cloud_to_structured(msg)
    x, y, z, rng = arr['x'], arr['y'], arr['z'], arr['range']
    az = np.degrees(np.arctan2(y, x)) % 360.0
    close = rng < range_thresh_mm
    exclude = np.zeros(len(arr), dtype=bool)
    for lo, hi in az_bands_deg:
        if hi > 360:
            band = (az >= lo) | (az <= (hi - 360.0))
        else:
            band = (az >= lo) & (az <= hi)
        exclude |= (close & band)
    dist_xy = np.sqrt(x**2 + y**2)
    in_radius = (dist_xy >= CYLINDER_INNER_RADIUS_M) & (dist_xy <= CYLINDER_OUTER_RADIUS_M)
    in_arc = (az >= ARC_AZIMUTH_DEG[0]) & (az <= ARC_AZIMUTH_DEG[1])
    exclude |= (in_radius & in_arc)
    kept = arr[~exclude]
    return structured_to_cloud(kept, msg.fields, msg.header, msg.point_step)

def main():
    bag_path = sys.argv[1]
    t0 = float(sys.argv[2])
    t1 = float(sys.argv[3])
    out_path = sys.argv[4]

    src = rosbag.Bag(bag_path)
    out_bag = rosbag.Bag(out_path, 'w')

    n_total, n_cloud = 0, 0
    for topic, msg, t in src.read_messages(start_time=rospy.Time.from_sec(t0), end_time=rospy.Time.from_sec(t1)):
        if topic == CLOUD_TOPIC:
            msg = filter_cloud_scan(msg)
            n_cloud += 1
        out_bag.write(topic, msg, t=t)
        n_total += 1
        if n_total % 20000 == 0:
            print('  ...%d messages processed (%d clouds filtered)' % (n_total, n_cloud))

    src.close()
    out_bag.close()
    print('total messages:', n_total, ' clouds filtered:', n_cloud)
    print('wrote', out_path)

if __name__ == '__main__':
    main()
