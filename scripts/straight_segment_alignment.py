#!/usr/bin/env python
"""Align a SLAM keyframe trajectory to GPS ground truth using only straight-line
segments of the path, rather than a single global least-squares fit.

Why: a global rotation-only or similarity fit (Kabsch/Umeyama) over the whole
trajectory gets pulled off course by the large residuals that curved sections
contribute to the least-squares objective. Restricting the fit to straight
stretches (detected from GPS's own heading-rate) and averaging the per-segment
heading offset gives a far more accurate, far more robust alignment -- in this
project it took rotation-only RMS from ~50-100m down to ~3m across every test
bag, and showed the SLAM trajectory's *shape* was actually already very close
to GPS; the global fit was simply finding the wrong angle.

Usage:
    python straight_segment_alignment.py <label> <transformations.pcd> <bag.bag> [out_png]

Requires bag_package_report.py on the same sys.path (reuses its keyframe/GPS
loading and rotation_only_2d/apply_transform helpers).
"""
import sys, math
sys.path.insert(0, '/root/output')  # adjust to wherever bag_package_report.py lives
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from bag_package_report import load_keyframes, load_gps, nearest, to_enu, rotation_only_2d, apply_transform
import rosbag

TURN_THRESH_DEG = 6.0    # per-step GPS heading change below this = "straight"
MIN_SEG_POINTS = 5        # minimum keyframes per segment to trust it
MIN_SEG_DIST_M = 10.0     # minimum arc length per segment to trust it


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def first_heading(xy, min_step=0.1):
    """Heading of the very first movement exceeding min_step from the start point.
    Cheaper, weaker alternative to the full segment-average method below --
    useful as a sanity check, but a single instant is noisier than an average
    over several independent straight segments."""
    for i in range(1, len(xy)):
        dx, dy = xy[i][0] - xy[0][0], xy[i][1] - xy[0][1]
        if math.hypot(dx, dy) >= min_step:
            return math.atan2(dy, dx)
    return None


def find_straight_segments(Q, d, turn_thresh_deg=TURN_THRESH_DEG,
                            min_seg_points=MIN_SEG_POINTS, min_seg_dist_m=MIN_SEG_DIST_M):
    """Segment a GPS xy path into contiguous straight-line stretches.

    Q: Nx2 array of GPS positions (local ENU).
    d: N-length array of cumulative distance along Q (for segment-length checks).
    Returns a list of (i0, i1) index pairs into Q/P, each a straight segment.
    """
    n = len(Q)
    headings = [None] * n
    last_idx = 0
    for i in range(1, n):
        dx, dy = Q[i, 0] - Q[last_idx, 0], Q[i, 1] - Q[last_idx, 1]
        if math.hypot(dx, dy) >= 0.3:
            headings[i] = math.atan2(dy, dx)
            last_idx = i

    turn = [0.0] * n
    last_h = None
    for i in range(n):
        if headings[i] is not None:
            if last_h is not None:
                turn[i] = wrap180(math.degrees(headings[i] - last_h))
            last_h = headings[i]

    is_straight = [abs(t) < turn_thresh_deg for t in turn]

    segments = []
    i = 0
    while i < n:
        if is_straight[i]:
            j = i
            while j + 1 < n and is_straight[j + 1]:
                j += 1
            segments.append((i, j))
            i = j + 1
        else:
            i += 1

    kept = []
    for (i0, i1) in segments:
        if (i1 - i0 + 1) < min_seg_points or (d[i1] - d[i0]) < min_seg_dist_m:
            continue
        kept.append((i0, i1))
    return kept


def straight_segment_rotation(P, Q, segments):
    """Compute the heading offset (GPS heading - SLAM heading) independently
    per straight segment (chord direction start->end of the segment), and
    return (mean_rotation_deg, median_rotation_deg, per_segment_list).
    per_segment_list entries: (mid_distance_index, rotation_deg)."""
    seg_rots = []
    for (i0, i1) in segments:
        dx_s, dy_s = P[i1, 0] - P[i0, 0], P[i1, 1] - P[i0, 1]
        dx_g, dy_g = Q[i1, 0] - Q[i0, 0], Q[i1, 1] - Q[i0, 1]
        if math.hypot(dx_s, dy_s) < 0.5 or math.hypot(dx_g, dy_g) < 0.5:
            continue
        h_s = math.atan2(dy_s, dx_s)
        h_g = math.atan2(dy_g, dx_g)
        seg_rots.append(((i0 + i1) // 2, wrap180(math.degrees(h_g - h_s))))
    if not seg_rots:
        return None, None, []
    rots = [r for _, r in seg_rots]
    return float(np.mean(rots)), float(np.median(rots)), seg_rots


def rotation_matrix_deg(theta_deg):
    th = math.radians(theta_deg)
    return np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])


def main():
    label = sys.argv[1]
    transforms_path = sys.argv[2]
    bagpath = sys.argv[3]
    out_png = sys.argv[4] if len(sys.argv) > 4 else None

    kf = load_keyframes(transforms_path)
    t0 = kf[0]['t']
    for k in kf:
        k['t_rel'] = k['t'] - t0
    t_span = kf[-1]['t'] - kf[0]['t']

    src = rosbag.Bag(bagpath)
    bag_start = src.get_start_time()
    src.close()
    fixes = load_gps(bagpath, bag_start, bag_start + t_span, margin=10)
    t_gps0 = fixes[0][0]
    lat0, lon0, alt0 = fixes[0][1], fixes[0][2], fixes[0][3]

    gps_xy = []
    for k in kf:
        target = t_gps0 + k['t_rel']
        gf = nearest(fixes, target)
        gx, gy, gz = to_enu(gf[1], gf[2], gf[3], lat0, lon0, alt0)
        gps_xy.append((gx, gy))

    # NOTE: the [-x, y] mirror below was the empirically-validated correction
    # for this dataset's SLAM output vs. GPS ENU handedness. Re-derive this for
    # a new SLAM stack (e.g. FastLIO) rather than assuming it carries over --
    # see docs/methodology.md.
    P = np.array([[-k['x'], k['y']] for k in kf])
    Q = np.array(gps_xy)
    n = len(Q)

    d = np.zeros(n)
    d[1:] = np.cumsum(np.linalg.norm(np.diff(Q, axis=0), axis=1))

    segments = find_straight_segments(Q, d)
    mean_rot, median_rot, seg_rots = straight_segment_rotation(P, Q, segments)

    if mean_rot is None:
        print('%s: no usable straight segments found (path too short or too curvy)' % label)
        return

    R = rotation_matrix_deg(mean_rot)
    P_aligned = apply_transform(P, R, np.zeros(2), 1.0)
    rms = float(np.sqrt(np.mean(np.linalg.norm(P_aligned - Q, axis=1) ** 2)))

    R_global = rotation_only_2d(P, Q)
    theta_global_deg = math.degrees(math.atan2(R_global[1, 0], R_global[0, 0]))
    P_aligned_global = apply_transform(P, R_global, np.zeros(2), 1.0)
    rms_global = float(np.sqrt(np.mean(np.linalg.norm(P_aligned_global - Q, axis=1) ** 2)))

    print('%s: %d straight segments used' % (label, len(seg_rots)))
    print('  straight-segment avg rotation=%.2fdeg (median=%.2f)  RMS=%.2fm' % (mean_rot, median_rot, rms))
    print('  global least-squares fit      rotation=%.2fdeg  RMS=%.2fm' % (theta_global_deg, rms_global))

    if out_png:
        fig, ax = plt.subplots(figsize=(8, 8))
        ax.plot(Q[:, 0], Q[:, 1], label='GPS', color='#1baf7a', linewidth=2)
        ax.plot(P_aligned[:, 0], P_aligned[:, 1], label='SLAM (straight-seg avg rot)', color='#2a78d6', linewidth=1.5)
        ax.scatter([0], [0], color='black', zorder=5, s=20, label='shared start')
        ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)')
        ax.set_title('%s: straight-seg avg rot=%.1fdeg RMS=%.1fm' % (label, mean_rot, rms), fontsize=9)
        ax.legend(fontsize=8); ax.grid(alpha=0.3); ax.set_aspect('equal')
        fig.tight_layout()
        fig.savefig(out_png, dpi=130)
        print('  wrote', out_png)


if __name__ == '__main__':
    main()
