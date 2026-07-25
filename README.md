# mcity-liorf

LIO-SAM/liorf-based LIDAR-inertial SLAM pipeline for Ouster lidar + 6-axis IMU data recorded on
the mcity test track, plus the pre-processing, filtering, and GPS-referenced evaluation tooling
built around it.

liorf is a fork of [LIO-SAM](https://github.com/TixiaoShan/LIO-SAM) by
[YJZLuckyBoy](https://github.com/YJZLuckyBoy/liorf) supporting 6-axis IMUs. The `liorf/` directory
here is a trimmed copy of that fork (only the mcity-specific config is kept; the full set of
example configs and demo media from upstream were dropped to keep this repo focused).

See `docs/methodology.md` for the full technical writeup: sensor calibration, IMU/point-cloud
filtering, and — most importantly — the GPS-alignment methodology (straight-segment rotation
averaging), which is the key transferable result for evaluating *any* SLAM stack against GPS
ground truth on this dataset, not just liorf.

## Layout

```
liorf/           vendored liorf source + configs
  config/liorf_mcity_ouster.yaml       validated config for the mcity rig: extrinsics,
                                        filter/noise params, topics (/lidar_front/os_cloud_node/*)
  config/liorf_parking_lot_ouster.yaml topics updated for the parking-lot-and-lurie rig
                                        (/ouster/points, /ouster/imu) -- NOTE: extrinsics, noise
                                        params, and self-return filter geometry are copied
                                        unchanged from the mcity config and have NOT been
                                        re-validated for this different vehicle; re-tune before
                                        trusting results from this config
  src/mapOptmization.cpp               includes added loop-closure diagnostic instrumentation
                                        ([RS-DIAG]/[SC-DIAG] prints) -- see docs/methodology.md
scripts/
  convert_ros2_to_ros1.py           converts a ROS2 (sqlite3/MCAP) bag to a ROS1 .bag, for
                                    rigs recorded in ROS2 (e.g. the parking-lot-and-lurie rig)
  filter_bag.py                    pre-processing: IMU low-pass filter + vehicle
                                    self-return point-cloud filter, streams a new bag
  filter_bag_full_passthrough.py   same filtering, but keeps every other topic
                                    (camera images etc.) untouched, for visual preview
  pcd_to_bag.py                    generic PCD -> ROS bag PointCloud2 converter
  bag_package_report.py            GPS-referenced evaluation: Z-axis check, alignment-free
                                    step comparison, Umeyama/rotation-only alignment, plots.
                                    GPS_TOPIC constant near the top selects which rig's GPS
                                    topic to read -- check message counts with `rosbag info`
                                    before trusting a topic name on a new bag/rig
  straight_segment_alignment.py    the corrected alignment method -- segments the path into
                                    straight stretches (via GPS heading-rate) and averages the
                                    per-segment heading offset, instead of one global fit
  build_aligned_viz_bag.py         builds a single bag (global map + trajectory + GPS
                                    trajectory, all in the same frame) for visual overlay
                                    inspection in Foxglove, using the straight-segment rotation
  run_full_package_batch.sh        orchestrates filter -> SLAM -> evaluation across all bags
docs/
  methodology.md                   full technical writeup / handoff notes
```

## Datasets / rigs

- **mcity** (original): Ouster + 6-axis IMU, mavros GPS (`/mavros/global_position/raw/fix`),
  recorded as native ROS1 bags. Use `liorf/config/liorf_mcity_ouster.yaml`.
- **parking-lot-and-lurie**: Ouster + Fixposition GNSS/INS, recorded as **ROS2** bags (MCAP
  storage) -- convert with `scripts/convert_ros2_to_ros1.py` first. GPS ground truth comes from
  `/fixposition/odometry_llh` (`sensor_msgs/NavSatFix`) -- note `/fixposition/gnss1`/`gnss2` were
  empty (0 messages) in the bags checked so far, despite being the more "obvious" topic name;
  always verify message counts with `rosbag info` rather than assuming. Use
  `liorf/config/liorf_parking_lot_ouster.yaml`, but re-tune extrinsics/noise/filter params for
  this vehicle before trusting results -- only the topic names have been updated so far.

## Environment

Built and run in a ROS Kinetic (Ubuntu 16.04 Xenial) container -- see `Dockerfile`. Requires
GTSAM 4.0 and a GeographicLib include-path fix (see Dockerfile comments) to build cleanly.

```
docker build -t mcity-liorf .
docker run --init -it -d --name mcity-liorf \
    -v /path/to/your/bags:/root/bags \
    mcity-liorf bash
docker exec -it mcity-liorf bash
```

Bags are read from `/root/bags` inside the container via that bind mount -- swap
`/path/to/your/bags` for wherever your `.bag` files actually live on the host. Since it's a bind
mount, dropping new bags into that host directory makes them show up at `/root/bags/` immediately;
you only need to stop/recreate the container (not rebuild the image) if you want to point at a
*different* host directory instead.

Inside the container:

```
cd ~/catkin_ws && catkin_make
source devel/setup.bash
```

## Running the pipeline

1. Place source bags under a `bags/` directory mounted into the container.
2. Filter a bag (removes vehicle self-return points, low-pass filters the IMU):
   `python scripts/filter_bag.py <in.bag> <t0> <t1> <out.bag>`
3. Launch the SLAM stack: `roslaunch liorf module_loam.launch`
4. Play the filtered bag: `rosbag play --clock -r 1 <out.bag>`
5. Save the map/trajectory: `rosservice call /liorf/save_map "resolution: 0.0\ndestination: '<dir>'"`
6. Evaluate against GPS ground truth: `python scripts/bag_package_report.py ...` or the more
   robust `python scripts/straight_segment_alignment.py <label> <dir>/transformations.pcd <bag> [out.png]`

`scripts/run_full_package_batch.sh` runs steps 2-6 across a list of bags in one go.

## Key result

A single global least-squares rotation fit between the SLAM trajectory and GPS ground truth gives
a poor alignment (tens to ~100m RMS) because curved sections dominate the fit. Restricting the fit
to straight-line segments and averaging the per-segment heading offset gives ~3m RMS across every
test bag -- the SLAM trajectory's shape matches GPS well; the global fit was just finding the wrong
angle. Full details in `docs/methodology.md`.
