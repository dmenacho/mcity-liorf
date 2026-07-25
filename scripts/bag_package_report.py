#!/usr/bin/env python
"""Generate the standard per-bag evaluation package:
  - Z-axis: SLAM-Z vs GPS-altitude over time
  - XY drift (alignment-free): step-to-step displacement magnitude, SLAM vs GPS
  - XY trajectory: Umeyama/Kabsch-aligned SLAM path overlaid on GPS ground truth
Writes a JSON with everything an HTML report needs.
"""
import sys, math, json
sys.path.insert(0, '/root/output')
import numpy as np
import rospy, rosbag
from pcd_to_bag import read_pcd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

R_EARTH = 6378137.0

# GPS/NavSatFix ground-truth topic. mcity rig (mavros): '/mavros/global_position/raw/fix'
# parking-lot-and-lurie rig (Fixposition, converted from ROS2): '/fixposition/odometry_llh'
# NOTE: /fixposition/gnss1 and gnss2 (raw receiver NavSatFix) were EMPTY (0 msgs) in the
# bags checked so far -- odometry_llh is the fusion engine's output in the same NavSatFix
# type, and is the one that actually has data. Verify message counts with `rosbag info`
# before trusting this on a new bag; don't assume the topic name carries over.
GPS_TOPIC = '/fixposition/odometry_llh'

def load_keyframes(path):
    fields, points = read_pcd(path)
    names = [f.name for f in fields]
    xi, yi, zi, ti = names.index('x'), names.index('y'), names.index('z'), names.index('time')
    kf = []
    for p in points:
        kf.append({'x': p[xi], 'y': p[yi], 'z': -p[zi], 't': p[ti]})
    kf.sort(key=lambda k: k['t'])
    return kf

def load_gps(bagpath, t_min, t_max, margin=10.0):
    src = rosbag.Bag(bagpath)
    fixes = []
    for topic, msg, t in src.read_messages(topics=[GPS_TOPIC],
                                            start_time=rospy.Time.from_sec(t_min - margin),
                                            end_time=rospy.Time.from_sec(t_max + margin)):
        fixes.append((t.to_sec(), msg.latitude, msg.longitude, msg.altitude))
    src.close()
    fixes.sort(key=lambda f: f[0])
    return fixes

def nearest(fixes, t):
    return min(fixes, key=lambda f: abs(f[0] - t))

def to_enu(lat, lon, alt, lat0, lon0, alt0):
    x = math.radians(lon - lon0) * R_EARTH * math.cos(math.radians(lat0))
    y = math.radians(lat - lat0) * R_EARTH
    z = alt - alt0
    return x, y, z

def pearson(a, b):
    a, b = np.array(a), np.array(b)
    return float(np.corrcoef(a, b)[0, 1])

def umeyama_2d(P, Q, with_scale=True):
    """Find R, t, (c) minimizing sum ||c*R.P_i + t - Q_i||^2. P, Q: Nx2 arrays."""
    muP, muQ = P.mean(axis=0), Q.mean(axis=0)
    Pc, Qc = P - muP, Q - muQ
    n = len(P)
    Sigma = np.dot(Pc.T, Qc) / n
    U, D, Vt = np.linalg.svd(Sigma)
    S = np.eye(2)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[-1, -1] = -1
    R = np.dot(np.dot(U, S), Vt)
    varP = np.mean(np.sum(Pc**2, axis=1))
    c = np.trace(np.dot(np.diag(D), S)) / varP if with_scale else 1.0
    t = muQ - c * np.dot(R, muP)
    return R, t, c

def apply_transform(P, R, t, c):
    return (c * np.dot(R, P.T).T) + t

def rotation_only_2d(P, Q):
    """Find R (about Z only) minimizing sum ||R.P_i - Q_i||^2. No translation, no scale --
    both are fixed by construction (shared origin, same physical units), so this can't
    hide real drift behind a fake scale/translation the way full Umeyama can."""
    n = len(P)
    H = np.dot(P.T, Q) / n
    U, D, Vt = np.linalg.svd(H)
    S = np.eye(2)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[-1, -1] = -1
    R = np.dot(np.dot(U, S), Vt)
    return R

def make_plots(out_prefix, t_rel, slam_z, gps_z, slam_steps, gps_steps, cum_slam, cum_gps,
                gps_xy, slam_aligned_xy, slam_rotonly_xy, stats):
    # 1. Z-axis
    fig, ax = plt.subplots(figsize=(10, 4))
    ax.plot(t_rel, slam_z, label='SLAM Z', color='#2a78d6', linewidth=1.5)
    ax.plot(t_rel, gps_z, label='GPS altitude', color='#1baf7a', linewidth=1.5)
    ax.set_xlabel('time (s)'); ax.set_ylabel('meters')
    ax.set_title('Z-axis: r=%.3f, RMS=%.2fm' % (stats['z_corr'], stats['z_rms']), fontsize=9)
    ax.legend(fontsize=8, loc='best'); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(out_prefix + '_1_zaxis.png', dpi=130); plt.close(fig)

    # 2. XY step-wise displacement (alignment-free drift check)
    fig, ax = plt.subplots(figsize=(10, 4))
    ax.plot(t_rel, slam_steps, label='SLAM step (m)', color='#2a78d6', linewidth=1.2)
    ax.plot(t_rel, gps_steps, label='GPS step (m)', color='#1baf7a', linewidth=1.2)
    ax.set_xlabel('time (s)'); ax.set_ylabel('meters / step')
    ax.set_title('XY step-to-step (alignment-free): r=%.3f' % stats['step_corr'], fontsize=9)
    ax.legend(fontsize=8, loc='best'); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(out_prefix + '_2_xystep.png', dpi=130); plt.close(fig)

    # 3. Cumulative distance
    fig, ax = plt.subplots(figsize=(10, 4))
    ax.plot(t_rel, cum_slam, label='SLAM cumulative (m)', color='#2a78d6', linewidth=1.5)
    ax.plot(t_rel, cum_gps, label='GPS cumulative (m)', color='#1baf7a', linewidth=1.5)
    ax.set_xlabel('time (s)'); ax.set_ylabel('cumulative meters')
    ax.set_title('Cumulative distance: ratio=%.3f' % stats['dist_ratio'], fontsize=9)
    ax.legend(fontsize=8, loc='best'); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(out_prefix + '_3_cumdist.png', dpi=130); plt.close(fig)

    # 4. Aligned XY trajectory overlay
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.plot(gps_xy[:, 0], gps_xy[:, 1], label='GPS', color='#1baf7a', linewidth=2.5)
    ax.plot(slam_aligned_xy[:, 0], slam_aligned_xy[:, 1], label='SLAM (Umeyama)', color='#2a78d6', linewidth=1.5)
    ax.scatter([gps_xy[0, 0]], [gps_xy[0, 1]], color='black', zorder=5, s=20, label='start')
    ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)')
    ax.set_title('scale=%.3f, rot=%.1fdeg, RMS=%.1fm' % (
        stats['scale'], stats['rotation_deg'], stats['align_rms']), fontsize=9)
    ax.legend(fontsize=8, loc='best'); ax.grid(alpha=0.3); ax.set_aspect('equal')
    fig.tight_layout(); fig.savefig(out_prefix + '_4_xytrajectory.png', dpi=130); plt.close(fig)

    # 5. Rotation-only XY trajectory overlay (translation=0, scale=1 fixed -- honest drift view)
    label5 = 'SLAM (mirror+rot)' if stats.get('mirrored') else 'SLAM (rotation-only)'
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.plot(gps_xy[:, 0], gps_xy[:, 1], label='GPS', color='#1baf7a', linewidth=2.5)
    ax.plot(slam_rotonly_xy[:, 0], slam_rotonly_xy[:, 1], label=label5, color='#2a78d6', linewidth=1.5)
    ax.scatter([gps_xy[0, 0]], [gps_xy[0, 1]], color='black', zorder=5, s=20, label='start')
    ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)')
    ax.set_title('rot=%.1fdeg, RMS=%.1fm (transl=0, scale=1)' % (
        stats['rotation_only_deg'], stats['align_rms_rotonly']), fontsize=9)
    ax.legend(fontsize=8, loc='best'); ax.grid(alpha=0.3); ax.set_aspect('equal')
    fig.tight_layout(); fig.savefig(out_prefix + '_5_xytrajectory_rotonly.png', dpi=130); plt.close(fig)

def main():
    label = sys.argv[1]
    transforms_path = sys.argv[2]
    bagpath = sys.argv[3]
    out_json = sys.argv[4]

    kf = load_keyframes(transforms_path)
    t_slam0 = kf[0]['t']
    for k in kf:
        k['t_rel'] = k['t'] - t_slam0
    t_slam_span = kf[-1]['t'] - kf[0]['t']

    src = rosbag.Bag(bagpath)
    bag_start = src.get_start_time()
    src.close()
    fixes = load_gps(bagpath, bag_start, bag_start + t_slam_span)
    t_gps0 = fixes[0][0]
    lat0, lon0, alt0 = fixes[0][1], fixes[0][2], fixes[0][3]

    rows = []
    for k in kf:
        target = t_gps0 + k['t_rel']
        gf = nearest(fixes, target)
        gx, gy, gz = to_enu(gf[1], gf[2], gf[3], lat0, lon0, alt0)
        rows.append({'t_rel': k['t_rel'], 'slam_x': k['x'], 'slam_y': k['y'], 'slam_z': k['z'],
                      'gps_x': gx, 'gps_y': gy, 'gps_z': gz})

    # --- Z comparison ---
    slam_z = [r['slam_z'] for r in rows]
    gps_z = [r['gps_z'] for r in rows]
    z_corr = pearson(slam_z, gps_z)
    z_rms = float(np.sqrt(np.mean((np.array(slam_z) - np.array(gps_z))**2)))

    # --- XY step-wise displacement magnitude (alignment-free drift check) ---
    slam_steps, gps_steps, cum_slam, cum_gps = [0.0], [0.0], [0.0], [0.0]
    for i in range(1, len(rows)):
        ds = math.hypot(rows[i]['slam_x']-rows[i-1]['slam_x'], rows[i]['slam_y']-rows[i-1]['slam_y'])
        dg = math.hypot(rows[i]['gps_x']-rows[i-1]['gps_x'], rows[i]['gps_y']-rows[i-1]['gps_y'])
        slam_steps.append(ds); gps_steps.append(dg)
        cum_slam.append(cum_slam[-1] + ds); cum_gps.append(cum_gps[-1] + dg)
    step_corr = pearson(slam_steps, gps_steps)
    total_slam_dist = cum_slam[-1]
    total_gps_dist = cum_gps[-1]

    # --- Kabsch/Umeyama alignment ---
    P = np.array([[r['slam_x'], r['slam_y']] for r in rows])
    Q = np.array([[r['gps_x'], r['gps_y']] for r in rows])
    R, t, c = umeyama_2d(P, Q, with_scale=True)
    P_aligned = apply_transform(P, R, t, c)
    residuals = np.linalg.norm(P_aligned - Q, axis=1)
    align_rms = float(np.sqrt(np.mean(residuals**2)))
    theta_deg = float(np.degrees(np.arctan2(R[1, 0], R[0, 0])))

    R_rigid, t_rigid, _ = umeyama_2d(P, Q, with_scale=False)
    P_aligned_rigid = apply_transform(P, R_rigid, t_rigid, 1.0)
    residuals_rigid = np.linalg.norm(P_aligned_rigid - Q, axis=1)
    align_rms_rigid = float(np.sqrt(np.mean(residuals_rigid**2)))

    # rotation-only (translation=0, scale=1 fixed by construction) -- can't hide drift behind
    # a fake scale/translation the way full Umeyama can; the honest "just heading offset" view.
    # MIRROR_XY: if set, mirror P across its own Y-axis (negate x) BEFORE fitting rotation --
    # tests whether the divergence is really a handedness/reflection mismatch (e.g. turns recorded
    # with the wrong sense) rather than accumulating drift. Combined with the rotation search over
    # all angles, mirroring either axis finds the same best-fit reflection+rotation, so the choice
    # of which axis to negate doesn't matter for the achievable fit quality.
    mirror_xy = len(sys.argv) > 6 and sys.argv[6].lower() == 'true'
    P_for_rot = P.copy()
    if mirror_xy:
        P_for_rot[:, 0] = -P_for_rot[:, 0]
    R_rot = rotation_only_2d(P_for_rot, Q)
    P_aligned_rot = apply_transform(P_for_rot, R_rot, np.zeros(2), 1.0)
    residuals_rot = np.linalg.norm(P_aligned_rot - Q, axis=1)
    align_rms_rot = float(np.sqrt(np.mean(residuals_rot**2)))
    theta_rot_deg = float(np.degrees(np.arctan2(R_rot[1, 0], R_rot[0, 0])))

    def thin(lst, n=300):
        if len(lst) <= n:
            return list(range(len(lst)))
        step = len(lst) / float(n)
        idx = []
        i = 0.0
        while int(i) < len(lst):
            idx.append(int(i)); i += step
        return idx

    idx = thin(rows)
    out = {
        'label': label,
        'n_keyframes': len(kf),
        'n_gps_fixes': len(fixes),
        'z_correlation': z_corr,
        'z_rms': z_rms,
        'xy_step_correlation': step_corr,
        'total_slam_dist_m': total_slam_dist,
        'total_gps_dist_m': total_gps_dist,
        'align_scale': float(c),
        'align_rotation_deg': theta_deg,
        'align_rms_similarity_m': align_rms,
        'align_rms_rigid_m': align_rms_rigid,
        'align_rotation_only_deg': theta_rot_deg,
        'align_rms_rotation_only_m': align_rms_rot,
        't': [round(rows[i]['t_rel'], 2) for i in idx],
        'slam_z': [round(rows[i]['slam_z'], 3) for i in idx],
        'gps_z': [round(rows[i]['gps_z'], 3) for i in idx],
        'slam_step': [round(slam_steps[i], 3) for i in idx],
        'gps_step': [round(gps_steps[i], 3) for i in idx],
        'cum_slam_dist': [round(cum_slam[i], 2) for i in idx],
        'cum_gps_dist': [round(cum_gps[i], 2) for i in idx],
        'gps_x': [round(rows[i]['gps_x'], 3) for i in idx],
        'gps_y': [round(rows[i]['gps_y'], 3) for i in idx],
        'slam_aligned_x': [round(float(P_aligned[i, 0]), 3) for i in idx],
        'slam_aligned_y': [round(float(P_aligned[i, 1]), 3) for i in idx],
        'slam_rotonly_x': [round(float(P_aligned_rot[i, 0]), 3) for i in idx],
        'slam_rotonly_y': [round(float(P_aligned_rot[i, 1]), 3) for i in idx],
    }

    with open(out_json, 'w') as f:
        json.dump(out, f)

    # --- matplotlib plots (full resolution, not thinned) ---
    t_rel_full = [r['t_rel'] for r in rows]
    stats = {
        'z_corr': z_corr, 'z_rms': z_rms, 'step_corr': step_corr,
        'dist_ratio': total_slam_dist / total_gps_dist,
        'scale': c, 'rotation_deg': theta_deg, 'align_rms': align_rms,
        'rotation_only_deg': theta_rot_deg, 'align_rms_rotonly': align_rms_rot,
        'mirrored': mirror_xy,
    }
    make_plots(out_json.rsplit('.', 1)[0], t_rel_full, slam_z, gps_z, slam_steps, gps_steps,
               cum_slam, cum_gps, Q, P_aligned, P_aligned_rot, stats)
    print('wrote plots:', out_json.rsplit('.', 1)[0] + '_{1_zaxis,2_xystep,3_cumdist,4_xytrajectory,5_xytrajectory_rotonly}.png')
    print('rotation-only fit: rotation=%.2fdeg  RMS=%.3fm (vs similarity RMS=%.3fm, rigid RMS=%.3fm)' % (
        theta_rot_deg, align_rms_rot, align_rms, align_rms_rigid))

    # --- write GPS ground truth + Umeyama-aligned SLAM trajectory as point clouds, same frame,
    #     for direct overlay inspection in Foxglove ---
    if len(sys.argv) > 5:
        from sensor_msgs.msg import PointField
        from sensor_msgs import point_cloud2
        out_bag_path = sys.argv[5]
        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        stamp = rospy.Time.from_sec(rospy.Time.now().to_sec() if rospy.core.is_initialized() else 0.0)
        try:
            import time as _time
            stamp = rospy.Time.from_sec(_time.time())
        except Exception:
            pass
        out_bag = rosbag.Bag(out_bag_path, 'w')
        gps_points = [(float(Q[i, 0]), float(Q[i, 1]), float(rows[i]['gps_z']), float(i)) for i in range(len(rows))]
        aligned_points = [(float(P_aligned[i, 0]), float(P_aligned[i, 1]), float(rows[i]['slam_z']), float(i)) for i in range(len(rows))]
        rotonly_points = [(float(P_aligned_rot[i, 0]), float(P_aligned_rot[i, 1]), float(rows[i]['slam_z']), float(i)) for i in range(len(rows))]
        gps_cloud = point_cloud2.create_cloud(rospy.Header(frame_id='map', stamp=stamp), fields, gps_points)
        aligned_cloud = point_cloud2.create_cloud(rospy.Header(frame_id='map', stamp=stamp), fields, aligned_points)
        rotonly_cloud = point_cloud2.create_cloud(rospy.Header(frame_id='map', stamp=stamp), fields, rotonly_points)
        out_bag.write('/gps_trajectory', gps_cloud, t=stamp)
        out_bag.write('/slam_trajectory_aligned', aligned_cloud, t=stamp)
        out_bag.write('/slam_trajectory_rotation_only', rotonly_cloud, t=stamp)
        out_bag.close()
        print('wrote', out_bag_path, 'with /gps_trajectory (%d pts) and /slam_trajectory_aligned (%d pts)' % (len(gps_points), len(aligned_points)))

    print('=== %s ===' % label)
    print('keyframes: %d  gps fixes: %d' % (len(kf), len(fixes)))
    print('Z: correlation=%.3f  rms=%.3f m' % (z_corr, z_rms))
    print('XY step correlation (alignment-free): %.3f' % step_corr)
    print('total distance -- SLAM: %.1fm  GPS: %.1fm  (ratio %.3f)' % (total_slam_dist, total_gps_dist, total_slam_dist/total_gps_dist))
    print('Umeyama alignment: scale=%.4f  rotation=%.2fdeg  RMS(similarity)=%.3fm  RMS(rigid, no scale)=%.3fm' % (
        c, theta_deg, align_rms, align_rms_rigid))
    print('wrote', out_json)

if __name__ == '__main__':
    main()
