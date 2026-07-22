#!/bin/bash
set -e
source /opt/ros/kinetic/setup.bash
source /root/catkin_ws/devel/setup.bash

BAGS="mcity_2024-11-27-12-26-20 mcity_2024-11-27-12-47-03 mcity_2024-11-27-13-31-03 mcity_2024-11-27-13-40-07"

for BAG in $BAGS; do
  echo "################################################################"
  echo "=== BAG: $BAG (full package: filtered IMU+pointcloud, GPS traj, figs 1/3/5-mirrored) ==="
  echo "################################################################"

  pkill -9 -f liorf_imageProjection 2>/dev/null || true
  pkill -9 -f liorf_imuPreintegration 2>/dev/null || true
  pkill -9 -f liorf_mapOptmization 2>/dev/null || true
  pkill -9 -f "roslaunch liorf" 2>/dev/null || true
  sleep 2

  echo "--- filtering (IMU low-pass + point cloud self-return removal) ---"
  rm -f /root/output/filtered_${BAG}.bag
  BAG_T0=$(python -c "import rosbag; print(rosbag.Bag('/root/bags/${BAG}.bag').get_start_time())")
  if [ "$BAG" == "mcity_2024-11-27-12-26-20" ]; then
    BAG_T1=$(python -c "print($BAG_T0 + 700.0)")
  else
    BAG_T1=$(python -c "import rosbag; print(rosbag.Bag('/root/bags/${BAG}.bag').get_end_time())")
  fi
  echo "bag time range: $BAG_T0 to $BAG_T1"
  python /root/output/filter_bag.py /root/bags/${BAG}.bag $BAG_T0 $BAG_T1 /root/output/filtered_${BAG}.bag

  rosparam load /root/catkin_ws/src/liorf/config/liorf_mcity_ouster.yaml
  LOGFILE="/tmp/loam_pkg_${BAG}.log"
  roslaunch liorf module_loam.launch > "$LOGFILE" 2>&1 &
  LOAM_PID=$!
  sleep 8

  echo "--- playing filtered bag ---"
  rosbag play --clock -r 1 /root/output/filtered_${BAG}.bag > /tmp/bagplay_pkg_${BAG}.log 2>&1
  echo "--- bag playback finished ---"

  sleep 3
  DEST="/output/pdc_maps_pkg_${BAG}/"
  rosservice call /liorf/save_map "resolution: 0.0
destination: '$DEST'"

  echo "--- crash/warning counts ---"
  echo -n "Large velocity: "; grep -c 'Large velocity' "$LOGFILE" || echo 0
  echo -n "process has died: "; grep -c 'process has died' "$LOGFILE" || echo 0

  echo "--- z-span check ---"
  python -c "
import sys
sys.path.insert(0, '/root/output')
from pcd_to_bag import read_pcd
for name in ['trajectory.pcd', 'GlobalMap.pcd']:
    fields, points = read_pcd('/root/output/pdc_maps_pkg_${BAG}/' + name)
    zi = [f.name for f in fields].index('z')
    zs = [p[zi] for p in points]
    print('%s: n=%d z_min=%.3f z_max=%.3f z_span=%.3f' % (name, len(points), min(zs), max(zs), max(zs)-min(zs)))
"

  echo "--- package report (figures 1,3,5 with mirror) ---"
  python /root/output/bag_package_report.py "$BAG" /root/output/pdc_maps_pkg_${BAG}/transformations.pcd /root/bags/${BAG}.bag /root/output/package_${BAG}.json /root/output/gps_vs_aligned_${BAG}.bag true

  echo "--- building viz bag (global_map + trajectory flipped, gps_trajectory raw) ---"
  python -c "
import sys, time, math
sys.path.insert(0, '/root/output')
import rospy, rosbag
from sensor_msgs.msg import PointField
from sensor_msgs import point_cloud2
from pcd_to_bag import read_pcd

R_EARTH = 6378137.0

def flip(points, yi, zi):
    out = []
    for p in points:
        p = list(p)
        p[yi] = -p[yi]
        p[zi] = -p[zi]
        out.append(tuple(p))
    return out

stamp = rospy.Time.from_sec(time.time())
out_bag = rosbag.Bag('/root/output/viz_${BAG}.bag', 'w')

fields, points = read_pcd('/root/output/pdc_maps_pkg_${BAG}/GlobalMap.pcd')
names = [f.name for f in fields]
yi, zi = names.index('y'), names.index('z')
points = flip(points, yi, zi)
cloud_msg = point_cloud2.create_cloud(rospy.Header(frame_id='map', stamp=stamp), fields, points)
out_bag.write('/global_map', cloud_msg, t=stamp)

fields2, points2 = read_pcd('/root/output/pdc_maps_pkg_${BAG}/trajectory.pcd')
names2 = [f.name for f in fields2]
yi2, zi2 = names2.index('y'), names2.index('z')
points2 = flip(points2, yi2, zi2)
traj_msg = point_cloud2.create_cloud(rospy.Header(frame_id='map', stamp=stamp), fields2, points2)
out_bag.write('/trajectory', traj_msg, t=stamp)

bagpath = '/root/bags/${BAG}.bag'
src = rosbag.Bag(bagpath)
t0 = src.get_start_time()
t1 = src.get_end_time()
src.close()
gsrc = rosbag.Bag(bagpath)
fixes = []
for topic, msg, t in gsrc.read_messages(topics=['/mavros/global_position/raw/fix'], start_time=rospy.Time.from_sec(t0), end_time=rospy.Time.from_sec(t1)):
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
print('wrote /root/output/viz_${BAG}.bag with', len(points), 'map pts,', len(points2), 'traj pts,', len(gps_points), 'gps pts')
"

  kill -9 $LOAM_PID 2>/dev/null || true
  pkill -9 -f liorf_imageProjection 2>/dev/null || true
  pkill -9 -f liorf_imuPreintegration 2>/dev/null || true
  pkill -9 -f liorf_mapOptmization 2>/dev/null || true
  sleep 2

  echo "=== DONE WITH $BAG ==="
  echo ""
done

echo "################################################################"
echo "=== ALL 4 BAGS COMPLETE ==="
echo "################################################################"
