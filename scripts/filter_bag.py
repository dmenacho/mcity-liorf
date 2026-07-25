#!/usr/bin/env python
"""Offline bag preprocessing: low-pass filter the IMU, remove vehicle self-return
points from the lidar cloud. Writes a new bag with just these two (filtered) topics,
which can be replayed through liorf unmodified."""
import sys, math
import numpy as np
import rospy, rosbag
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs import point_cloud2

# mcity rig: '/lidar_front/os_cloud_node/imu' / '/lidar_front/os_cloud_node/points'
# parking-lot-and-lurie rig: '/ouster/imu' / '/ouster/points'
IMU_TOPIC = '/ouster/imu'
CLOUD_TOPIC = '/ouster/points'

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

def add_missing_fields(arr, fields, msg, names):
    """Some Ouster driver versions publish a minimal cloud (just x,y,z -- no range,
    ring, or per-point time). liorf's imageProjection.cpp *fatally* shuts down if
    'ring' is absent, and disables motion-deskew (with a warning) if time/t is
    absent. If the cloud is organized (msg.height == number of beams, matching
    N_SCAN), the ring index can be recovered directly from each point's row
    position -- no need for the field to already exist. Returns a possibly-wider
    structured array plus the matching (possibly-extended) field list."""
    have = set(names)
    extra_names, extra_dtypes, extra_cols = [], [], []

    if 'range' not in have:
        rng_m = np.sqrt(arr['x'].astype(np.float64)**2 + arr['y'].astype(np.float64)**2
                        + arr['z'].astype(np.float64)**2)
        extra_names.append('range'); extra_dtypes.append('u4')
        extra_cols.append((rng_m * 1000.0).astype(np.uint32))  # convention: range in mm

    if 'ring' not in have:
        if msg.height <= 1:
            raise ValueError("cloud has no 'ring' field and is not organized "
                              "(height=%d) -- can't recover ring index" % msg.height)
        ring = (np.arange(len(arr)) // msg.width).astype(np.uint16)
        extra_names.append('ring'); extra_dtypes.append('u2')
        extra_cols.append(ring)

    if 'time' not in have and 't' not in have:
        # approximate per-point time offset within the scan assuming constant
        # angular velocity across the 360deg sweep (the standard LOAM-style
        # assumption) -- column position within the row gives azimuth fraction.
        scan_period_s = 0.1  # 10Hz Ouster rotation, matches this rig's ~9.9Hz observed rate
        col = np.arange(len(arr)) % msg.width
        t_offset = (col.astype(np.float64) / msg.width) * scan_period_s
        extra_names.append('time'); extra_dtypes.append('f4')
        extra_cols.append(t_offset.astype(np.float32))

    if not extra_names:
        return arr, fields, names

    new_offsets = [f.offset for f in fields]
    point_step = max(f.offset + np.dtype(PF_DTYPE[f.datatype]).itemsize for f in fields)
    new_fields = list(fields)
    new_dt_fields = {'names': list(names), 'formats': [arr.dtype[n] for n in names],
                      'offsets': new_offsets, 'itemsize': point_step}
    for name, fmt, col in zip(extra_names, extra_dtypes, extra_cols):
        new_dt_fields['names'].append(name)
        new_dt_fields['formats'].append(fmt)
        new_dt_fields['offsets'].append(point_step)
        pf_datatype = {'u2': PointField.UINT16, 'u4': PointField.UINT32, 'f4': PointField.FLOAT32}[fmt]
        new_fields.append(PointField(name=name, offset=point_step, datatype=pf_datatype, count=1))
        point_step += np.dtype(fmt).itemsize
    new_dt_fields['itemsize'] = point_step

    new_dt = np.dtype(new_dt_fields)
    new_arr = np.zeros(len(arr), dtype=new_dt)
    for n in names:
        new_arr[n] = arr[n]
    for name, col in zip(extra_names, extra_cols):
        new_arr[name] = col
    return new_arr, new_fields, new_dt_fields['names']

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

# arc-segment exclusion: a partial cylindrical shell (constant height) restricted to an azimuth
# range -- the self-return zone. Values below are for the parking-lot-and-lurie rig, found via
# an azimuth histogram of points in the 0.8-2.0m band (dense, consistent ~334-36deg cluster,
# background elsewhere) -- see conversation/methodology notes. This is a DIFFERENT azimuth
# location than the mcity rig's 140-220deg (rear) -- self-return geometry does not transfer
# between vehicles, always re-derive empirically for a new rig rather than assuming these values.
# mcity rig values were: inner=1.5-1.8m, outer=3.0-3.2m, azimuth=140-220deg (rear-mounted bracket).
CYLINDER_INNER_RADIUS_M = 0.8
CYLINDER_OUTER_RADIUS_M = 2.0
ARC_AZIMUTH_DEG = (330.0, 396.0)  # wraps through 0deg (hi > 360 signals wraparound, same convention as az_bands_deg below)

def filter_cloud_scan(msg, range_thresh_mm=2000.0, az_bands_deg=((359.0, 361.0), (150.0, 210.0))):
    arr, names = cloud_to_structured(msg)

    # input may have NaN-padded invalid points (is_dense=False) -- drop those first,
    # since our output must be is_dense=True (no NaN padding allowed downstream)
    valid = np.isfinite(arr['x']) & np.isfinite(arr['y']) & np.isfinite(arr['z'])
    if not valid.all():
        arr = arr[valid]

    arr, fields, names = add_missing_fields(arr, msg.fields, msg, names)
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
    if ARC_AZIMUTH_DEG[1] > 360:
        in_arc = (az >= ARC_AZIMUTH_DEG[0]) | (az <= (ARC_AZIMUTH_DEG[1] - 360.0))
    else:
        in_arc = (az >= ARC_AZIMUTH_DEG[0]) & (az <= ARC_AZIMUTH_DEG[1])
    exclude |= (in_radius & in_arc)
    kept = arr[~exclude]
    new_msg = structured_to_cloud(kept, fields, msg.header, arr.dtype.itemsize)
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
