# Context handoff: LIDAR-inertial SLAM on Ouster + 6-axis IMU (mcity dataset)

Prior work was done with liorf (a LIO-SAM fork). This summary captures the data-handling,
calibration, and evaluation techniques that were found necessary — most of it applies to any
LIO pipeline, including FastLIO.

## Dataset / sensors
- Ouster lidar, 128-beam, organized `PointCloud2` with fields: `x,y,z,intensity,t,reflectivity,ring,ambient,range` (range in mm).
- IMU: 6-axis (accel + gyro only, no magnetometer), 100 Hz, rigidly mounted with the lidar.
- Topics: lidar `/lidar_front/os_cloud_node/points`, IMU `/lidar_front/os_cloud_node/imu`.
- Ground truth for evaluation only (not fused into SLAM): GPS at `/mavros/global_position/raw/fix` (lat/lon/alt).
- Vehicle-mounted, driven on a mixed on/off-road test track (mcity), including hilly terrain (real Z variation, not flat-world).
- ROS Kinetic / Python 2.7 environment for all tooling (no `@` matrix operator — use `np.dot`).

## IMU–lidar extrinsic calibration
- Correct rotation between IMU frame and lidar frame is a **Z-axis sign flip only**:
  `diag(1, 1, -1)` (i.e. `[[1,0,0],[0,1,0],[0,0,-1]]`). This is a **reflection** (det = -1), not a
  physically-mountable rotation — treat it as a data/driver convention quirk (Ouster IMU report
  format), not a real extrinsic rotation.
- Validated two ways: (1) stationary accelerometer should read gravity with the correct sign after
  the flip; (2) gyro-reported turn direction must match the vehicle's actual turn direction as seen
  in GPS course-over-ground during real turns.
- Other rotation hypotheses tested and rejected as unstable/non-reproducible across bags: identity,
  180°-about-Z, combined Y+Z flip. Z-only flip was the one that reproduced consistently across all
  test bags.
- Translation extrinsic (IMU-to-lidar lever arm) used: `[0.006253, -0.011775, 0.011645]` m — small,
  as expected for a rigidly co-mounted unit.

## IMU noise
- Ouster's spinning mechanism injects real vibration noise into the IMU — found a sharp spectral
  peak around **21 Hz** via FFT of the raw accel/gyro signal.
- Applied a **windowed-sinc FIR low-pass filter**, cutoff ≈ 4 Hz, at the native 100 Hz IMU rate,
  zero-phase (symmetric kernel, `np.convolve(..., mode='same')`), applied per-axis to accel and gyro
  before feeding the SLAM pipeline.
- In liorf's config this also meant loosening the default IMU noise/bias priors substantially:
  `imuAccNoise: 0.1`, `imuGyrNoise: 0.02`, `imuAccBiasN: 0.001`, `imuGyrBiasN: 0.0005` (all higher
  than typical defaults) — the underlying IMU is noisier than a clean handheld/drone unit due to the
  motor vibration, and preintegration/covariance tuning should reflect that regardless of which LIO
  stack consumes it.

## Point cloud pre-processing: vehicle self-return removal
- The vehicle's own body (roof rack / rear bracket) reflects back into the point cloud as a false
  static object at every scan, distorting the map and confusing scan-matching.
- Iteratively converged on: an **arc-segment exclusion** — a partial cylindrical shell (constant
  height, all Z), radius band **~1.5–1.8 m inner to ~3.0–3.2 m outer** (values shifted slightly
  across iterations; ~1.8/3.0 was the long-validated baseline), restricted to an azimuth window of
  roughly **140–220°** (rear of vehicle). Do NOT use a full 360° cylinder — that also strips real
  environment geometry at other azimuths and degrades scan-matching quality/tracking stability.
- Additionally removed a couple of narrow near-touch azimuth spikes at very close range
  (`range < ~2 m`) around 0° and ~150-210°, which were sensor-mount-adjacent reflections.
- Practical bug to avoid: azimuth is computed as `atan2(y,x) % 360`, so a wraparound band (e.g.
  crossing 0°/360°) must be split as `(az >= lo) | (az <= hi-360)`, not `(az >= lo) & (az <= hi)` —
  getting the wraparound condition wrong silently lets the whole band through unfiltered.
- Filtering more aggressively (larger radius band / wider azimuth) increased the *rate* of scan-
  matching divergence/tracking failure in testing (occasional large z-span blowups, "large velocity"
  warnings) — worth being conservative here; over-filtering can strip real structure the scan-matcher
  needs, not just the vehicle body.
- Implementation notes for building filtered bags: stream-process one scan at a time (don't
  accumulate all filtered `PointCloud2` messages in a Python list before writing — this caused a
  19GB+ memory leak); after removing points, set `is_dense = True` on the output message if no NaN
  padding remains (an incorrect `is_dense = False` caused the LIO front-end to reject every scan as
  "not in dense format").

## GPS ground-truth comparison methodology
- Local ENU projection from lat/lon (equirectangular approximation, fine for track-scale distances):
  `x = radians(lon-lon0) * R_EARTH * cos(radians(lat0))`, `y = radians(lat-lat0) * R_EARTH`,
  `z = alt - alt0`, with `R_EARTH = 6378137.0`.
- Time correspondence between SLAM keyframes and GPS fixes: **nearest-neighbor in elapsed time**,
  not absolute epoch — SLAM's internal clock may not share the bag's real epoch (seen values ~2374s
  instead of the bag's real ~1.73e9s epoch), so align both series by elapsed time since their own
  start, not by matching raw timestamps.
- Point correspondence for alignment/error metrics should always be **time-based**, never spatial
  nearest-neighbor (spatial matching can silently pick a wrong-but-nearby point and hide real error).

## Alignment methodology — the key finding
This is the most important transferable result, independent of which SLAM stack produced the trajectory:

- A single global least-squares rotation fit (Kabsch/Procrustes / Umeyama, with or without free
  scale/translation) over the **whole trajectory** gives a poor, misleading alignment (tens to ~100 m
  RMS in this dataset) — because curved sections contribute large residuals that pull the fitted
  angle away from the true value.
- **Fix: segment the path into straight-line stretches (using the GPS's own heading-rate to detect
  "not turning" segments, e.g. |heading change per step| < ~6°, minimum segment length ~5 points /
  10 m), compute the heading offset independently per straight segment (just the chord direction
  from segment start to end, for both SLAM and GPS), and average across segments.** This gave
  RMS ≈ 3 m across every test bag — roughly a 10-50x improvement over the global least-squares fit,
  and revealed that the SLAM trajectory's *shape* actually matches GPS very well; the earlier global
  fit was simply finding the wrong rotation angle.
- A cheaper, weaker version of the same idea: use only the very first meaningful movement (first
  step exceeding ~0.1 m from the start) to get a single heading-offset estimate. This also
  outperformed the global fit substantially, but the multi-segment average is more robust (many
  independent, mutually-consistent samples spread across the whole path, vs. one single instant).
- Translation should be fixed at the shared start point (0,0) rather than fit freely — both
  trajectories are defined to start at the same physical location, so free translation just hides
  real rotation error.
- Scale should be checked but is typically ≈1.0 once rotation is done correctly — don't assume scale
  drift is present without checking; in this dataset freeing scale changed nothing once the rotation
  was found correctly.

## Loop closure — a clarification worth carrying forward
- Loop closure (whichever place-recognition/backend is used) enforces **internal self-consistency**
  of the map — "this revisited point should coincide with where I last saw it in my own coordinate
  frame." It does **not** and structurally **cannot** correct a uniform/global orientation bias
  relative to an external reference (GPS heading), because it never sees that external reference.
- Don't conflate "loop closure isn't fixing my GPS-referenced heading error" with "loop closure isn't
  firing" — check actual acceptance logs/counts before concluding it's inactive; in this project loop
  closure was in fact firing frequently (confirmed via added debug instrumentation) despite an
  earlier, incorrect assumption that it never fired (that assumption was based on the absence of a
  log print statement that simply didn't exist in the success path — not on any real evidence).
- **Relevant for FastLIO**: vanilla FastLIO2 is pure odometry + local mapping via an iterated Kalman
  filter — it has **no loop closure or pose-graph backend at all**. If global consistency /
  drift correction against revisits is needed, that requires pairing it with a separate backend
  (e.g. FAST-LIO-SAM or similar), not something in FastLIO2 itself.

## Environment-specific considerations
- Track includes real elevation change (hills) — Z should be checked against GPS altitude
  independently of the XY alignment; don't assume a flat-world approximation.
- Some recorded bags are short (~7s) stationary snippets with no real vehicle motion — filter these
  out of any batch evaluation; they're not usable for trajectory comparison.
- A couple of bags occasionally showed intermittent tracking divergence (extreme z-span, large-
  velocity warnings) on repeat runs with identical settings and then ran cleanly on retry —
  appears to be run-to-run flakiness (likely real-time playback timing sensitivity) rather than a
  deterministic function of filter parameters. Worth a retry before concluding a config change broke
  something.
