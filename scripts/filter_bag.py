#!/usr/bin/env python
"""Offline bag preprocessing: low-pass filter the IMU, remove vehicle self-return
points from the lidar cloud. Writes a new bag with just these two (filtered) topics,
which can be replayed through liorf unmodified."""
import sys, math
import numpy as np
import rospy, rosbag
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs import point_cloud2

IMU_TOPIC = '/lidar_front/os_cloud_node/imu'
CLOUD_TOPIC = '/lidar_front/os_cloud_node/points'

# ---- IMU low-pass filter (windowed-sinc FIR, zero-phase via symmetric kernel + 'same' convolution) ----
def design_lowpass(fs, fc, numtaps=101):
    m = numtaps - 1
    n = np.arange(numtaps) - m / 2.0
    h = np.sinc(2 * fc / fs * n)
    window = np.hamming(numtaps)
    h = h * window
    h = h / np.sum(h)  # unit DC gain
    return h

def filter_imu(bag_in, t0, t1, fs=100.0, fc=4.0):
    ax, ay, az, gx, gy, gz, msgs = [], [], [], [], [], [], []
    for topic, msg, t in bag_in.read_messages(topics=[IMU_TOPIC],
                                               start_time=rospy.Time.from_sec(t0),
                                               end_time=rospy.Time.from_sec(t1)):
        ax.append(msg.linear_acceleration.x); ay.append(msg.linear_acceleration.y); az.append(msg.linear_acceleration.z)
        gx.append(msg.angular_velocity.x); gy.append(msg.angular_velocity.y); gz.append(msg.angular_velocity.z)
        msgs.append(msg)
    print('IMU messages read:', len(msgs))

    h = design_lowpass(fs, fc)
    filt = lambda s: np.convolve(np.array(s), h, mode='same')
    fax, fay, faz = filt(ax), filt(ay), filt(az)
    fgx, fgy, fgz = filt(gx), filt(gy), filt(gz)

    out = []
    for i, msg in enumerate(msgs):
        msg.linear_acceleration.x = float(fax[i])
        msg.linear_acceleration.y = float(fay[i])
        msg.linear_acceleration.z = float(faz[i])
        msg.angular_velocity.x = float(fgx[i])
        msg.angular_velocity.y = float(fgy[i])
        msg.angular_velocity.z = float(fgz[i])
        out.append(msg)
    return out

# ---- point cloud self-return removal ----
PF_DTYPE = {
    PointField.FLOAT32: 'f4', PointField.FLOAT64: 'f8',
    PointField.UINT8: 'u1', PointField.UINT16: 'u2', PointField.UINT32: 'u4',
    PointField.INT8: 'i1', PointField.INT16: 'i2', PointField.INT32: 'i4',
}

def cloud_to_structured(msg):
    names = [f.name for f in msg.fields]
    offsets = [f.offset for f in msg.fields]
    dtypes = [PF_DTYPE[f.datatype] for f in msg.fields]
    # build dtype with explicit offsets to match the packed C struct (point_step may include padding)
    dt = np.dtype({'names': names, 'formats': dtypes, 'offsets': offsets, 'itemsize': msg.point_step})
    arr = np.frombuffer(msg.data, dtype=dt)
    return arr, names

def structured_to_cloud(arr, fields, header, point_step):
    data = arr.tobytes()
    new_msg = PointCloud2()
    new_msg.header = header
    new_msg.height = 1
    new_msg.width = len(arr)
    new_msg.fields = fields
    new_msg.is_bigendian = False
    new_msg.point_step = point_step
    new_msg.row_step = point_step * len(arr)
    new_msg.is_dense = True  # no NaN padding left in the array, just fewer valid points
    new_msg.data = data
    return new_msg

# arc-segment exclusion: a partial cylindrical shell (constant height, radius 1.8-3.0m) restricted
# to azimuth 155-205deg -- the confirmed, whole-run-consistent extent of the rear-bracket self-return,
# refined from the full-360 cylinder (which also removed real environment at other azimuths).
CYLINDER_INNER_RADIUS_M = 1.5
CYLINDER_OUTER_RADIUS_M = 3.0
ARC_AZIMUTH_DEG = (140.0, 220.0)  # widened further, more aggressive pass

def filter_cloud_scan(msg, range_thresh_mm=2000.0, az_bands_deg=((359.0, 361.0), (150.0, 210.0))):
    arr, names = cloud_to_structured(msg)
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
    new_msg = structured_to_cloud(kept, msg.fields, msg.header, msg.point_step)
    return new_msg, exclude.sum(), len(arr)

def stream_filter_clouds(bag_in, out_bag, t0, t1):
    total_removed, total_points, n_scans = 0, 0, 0
    for topic, msg, t in bag_in.read_messages(topics=[CLOUD_TOPIC],
                                               start_time=rospy.Time.from_sec(t0),
                                               end_time=rospy.Time.from_sec(t1)):
        new_msg, removed, total = filter_cloud_scan(msg)
        out_bag.write(CLOUD_TOPIC, new_msg, t=new_msg.header.stamp)
        total_removed += removed
        total_points += total
        n_scans += 1
        if n_scans % 500 == 0:
            print('  ...%d scans processed' % n_scans)
    print('cloud scans:', n_scans, ' avg points removed/scan: %.0f / %.0f (%.1f%%)' % (
        total_removed / float(n_scans), total_points / float(n_scans), 100.0 * total_removed / total_points))

def main():
    bag_path = sys.argv[1]
    t0 = float(sys.argv[2])
    t1 = float(sys.argv[3])
    out_path = sys.argv[4]

    out_bag = rosbag.Bag(out_path, 'w')

    # IMU: cheap (just floats), fine to batch in memory
    src = rosbag.Bag(bag_path)
    print('=== filtering IMU ===')
    imu_msgs = filter_imu(src, t0, t1)
    src.close()
    for msg in imu_msgs:
        out_bag.write(IMU_TOPIC, msg, t=msg.header.stamp)
    del imu_msgs

    # point clouds: the memory-heavy part -- stream straight to the output bag, never
    # accumulate more than one scan in memory at a time
    src = rosbag.Bag(bag_path)
    print('=== filtering point clouds (streaming) ===')
    stream_filter_clouds(src, out_bag, t0, t1)
    src.close()

    out_bag.close()
    print('wrote', out_path)

if __name__ == '__main__':
    main()
