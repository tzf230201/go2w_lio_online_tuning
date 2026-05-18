#!/usr/bin/env python3
"""
calibrate_extrinsic.py
======================
Kalibrasi offline rotasi ekstrinsik LiDAR→IMU.

Algoritma:
  1. Parse IMU dari bag (CDR tanpa padding setelah string)
  2. Gravity analysis: mean acc periode diam → arah "atas" di IMU frame
  3. Ground RANSAC dari LiDAR: normal lantai → arah "atas" di LiDAR frame
  4. Gravity alignment: rotasi minimum yang memetakan LiDAR-up → IMU-gravity (2 DoF)
  5. Yaw via translational motion matching:
       - Cari periode gerak lurus (|omega| kecil, robot bergerak)
       - Arah gerak di LiDAR: centroid shift antar scan (averaged)
       - Arah gerak di IMU: integrasi acc horizontal (gravity-corrected)
       - Kandidat yaw terbaik: cos-similarity tertinggi antara kedua arah
       - Fallback ke yaw=180° jika tidak konklusif (sesuai YAML asli)
  6. Update YAML dengan extrinsic_R terbaik + extrinsic_est_en: true
"""

import sqlite3, struct, re
import numpy as np
from scipy.spatial.transform import Rotation as Rot

BAG  = "/home/apon/ros2_ws/unitree_utlidar_lowlevel_bag/unitree_utlidar_lowlevel_bag_0.db3"
YAML = "/home/apon/ros2_ws/src/unitree_lio/config/utlidar_fastlio.yaml"

# ─────────────────────────────────────────────────────────────────────────────
# CDR Parsing
# ─────────────────────────────────────────────────────────────────────────────

def parse_imu(data):
    """
    Parse sensor_msgs/msg/Imu CDR (FastDDS, NO alignment padding after string).
    Layout:
      [4]  CDR header
      [8]  stamp (sec, nsec) uint32
      [4]  frame_id length
      [N]  frame_id bytes (incl null term, NO padding after)
      [32] quaternion x,y,z,w float64
      [72] orientation_covariance
      [24] angular_velocity x,y,z float64
      [72] angular_velocity_covariance
      [24] linear_acceleration x,y,z float64
    """
    off = 4
    sec, nsec = struct.unpack_from('<II', data, off); off += 8
    n   = struct.unpack_from('<I',  data, off)[0];    off += 4
    off += n
    off += 32   # quaternion
    off += 72   # orientation_covariance
    gx, gy, gz = struct.unpack_from('<3d', data, off); off += 24
    off += 72   # angular_velocity_covariance
    ax, ay, az = struct.unpack_from('<3d', data, off)
    return sec + nsec*1e-9, np.array([ax,ay,az]), np.array([gx,gy,gz])

def parse_cloud_xyz(data):
    """Parse sensor_msgs/msg/PointCloud2 → (t, Nx3 float32)"""
    off = 4
    sec, nsec = struct.unpack_from('<II', data, off); off += 8
    n   = struct.unpack_from('<I',  data, off)[0]; off += 4
    off += n
    if off % 4: off += 4 - off%4
    height = struct.unpack_from('<I', data, off)[0]; off += 4
    width  = struct.unpack_from('<I', data, off)[0]; off += 4
    nf     = struct.unpack_from('<I', data, off)[0]; off += 4
    field_offsets = {}
    for _ in range(nf):
        fn = struct.unpack_from('<I', data, off)[0]; off += 4
        fname = data[off:off+fn-1].decode(); off += fn
        if off%4: off += 4-off%4
        fo = struct.unpack_from('<I', data, off)[0]; off += 4
        dt = struct.unpack_from('<B', data, off)[0]; off += 1
        if off%4: off += 4-off%4
        off += 4  # count
        field_offsets[fname] = fo
    off += 1
    if off%4: off += 4-off%4
    point_step = struct.unpack_from('<I', data, off)[0]; off += 4
    _          = struct.unpack_from('<I', data, off)[0]; off += 4
    dlen       = struct.unpack_from('<I', data, off)[0]; off += 4
    raw = data[off:off+dlen]
    n_pts = dlen // point_step
    xyz = np.frombuffer(raw, dtype=[('raw','u1',point_step)]).view(
        dtype=np.float32).reshape(n_pts, point_step//4)
    xo = field_offsets.get('x',0)//4
    yo = field_offsets.get('y',4)//4
    zo = field_offsets.get('z',8)//4
    pts = np.column_stack([xyz[:,xo], xyz[:,yo], xyz[:,zo]])
    return sec + nsec*1e-9, pts

def load_bag(bag_path):
    conn = sqlite3.connect(bag_path)
    cur  = conn.cursor()

    cur.execute("SELECT id FROM topics WHERE name='/utlidar/imu'")
    iid = cur.fetchone()[0]
    cur.execute("SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp", (iid,))
    imu_rows = cur.fetchall()

    cur.execute("SELECT id FROM topics WHERE name='/utlidar/cloud'")
    lid = cur.fetchone()[0]
    cur.execute("SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp", (lid,))
    lid_rows = cur.fetchall()

    conn.close()
    return imu_rows, lid_rows

# ─────────────────────────────────────────────────────────────────────────────
# Step 1 – Gravity dari IMU
# ─────────────────────────────────────────────────────────────────────────────

def find_gravity(imu_list):
    accs  = np.array([a for _,a,_ in imu_list])
    t0    = imu_list[0][0]
    mask  = np.array([t-t0 < 5.0 for t,_,_ in imu_list])
    accs5 = accs[mask]
    W = max(20, len(accs5)//5)
    best_var, best_mean = np.inf, accs5[:W].mean(axis=0)
    for i in range(len(accs5)-W):
        w = accs5[i:i+W]
        v = float(w.var(axis=0).sum())
        if v < best_var:
            best_var   = v
            best_mean  = w.mean(axis=0)
    mag = np.linalg.norm(best_mean)
    print(f"    acc static = {best_mean.round(4)} m/s²  |g|={mag:.3f}")
    if abs(mag - 9.8) > 2.0:
        print(f"    [WARN] |g|={mag:.3f} jauh dari 9.8 — mungkin bukan m/s²?")
    return best_mean / mag

# ─────────────────────────────────────────────────────────────────────────────
# Step 2 – Ground plane RANSAC dari LiDAR
# ─────────────────────────────────────────────────────────────────────────────

def fit_ground_ransac(pts, n_iter=500, thr=0.05):
    mask  = np.isfinite(pts).all(axis=1) & (np.linalg.norm(pts,axis=1)<15)
    pts   = pts[mask]
    rng   = np.random.default_rng(0)
    best_n, best_cnt = np.array([0.,0.,1.]), 0
    for _ in range(n_iter):
        idx  = rng.choice(len(pts), 3, replace=False)
        p0,p1,p2 = pts[idx]
        n = np.cross(p1-p0, p2-p0)
        nl = np.linalg.norm(n)
        if nl < 1e-6: continue
        n /= nl
        cnt = int((np.abs((pts-p0)@n) < thr).sum())
        if cnt > best_cnt:
            best_cnt, best_n = cnt, n
    if best_n[2] < 0: best_n = -best_n
    print(f"    ground normal = {best_n.round(4)}  inliers={best_cnt}/{len(pts)}")
    return best_n

# ─────────────────────────────────────────────────────────────────────────────
# Step 3 – Rotasi alignment
# ─────────────────────────────────────────────────────────────────────────────

def rotation_from_to(v_from, v_to):
    a = v_from / np.linalg.norm(v_from)
    b = v_to   / np.linalg.norm(v_to)
    c = np.cross(a, b)
    d = float(a @ b)
    if d < -1+1e-8:
        perp = np.array([1.,0.,0.]) if abs(a[0])<0.9 else np.array([0.,1.,0.])
        ax   = np.cross(a, perp); ax /= np.linalg.norm(ax)
        return Rot.from_rotvec(np.pi*ax).as_matrix()
    s = np.linalg.norm(c)
    if s < 1e-10: return np.eye(3)
    K = np.array([[0,-c[2],c[1]],[c[2],0,-c[0]],[-c[1],c[0],0]])
    return np.eye(3) + K + K@K*((1-d)/(s*s))

# ─────────────────────────────────────────────────────────────────────────────
# Step 4 – Yaw via translational motion direction matching
# ─────────────────────────────────────────────────────────────────────────────

def _project_horizontal(v, up):
    """Remove vertical component and normalize."""
    up = up / np.linalg.norm(up)
    h  = v - up * float(v @ up)
    n  = np.linalg.norm(h)
    return h / n if n > 1e-6 else None

def find_imu_motion_windows(imu_list, t0, max_omega=0.20, min_dt=0.15,
                            search_start=3.0, search_end=60.0):
    """
    Enumerate 0.15s windows of straight-line motion.
    Returns list of (t_start, t_end, mean_acc_raw) for promising windows.
    """
    dt_list = np.diff([t for t,_,_ in imu_list])
    dt_med  = float(np.median(dt_list))            # ~0.004s at 248Hz
    W_samples = max(5, int(min_dt / dt_med))

    windows = []
    for i in range(W_samples, len(imu_list) - W_samples):
        t = imu_list[i][0]
        rel = t - t0
        if rel < search_start or rel > search_end:
            continue
        chunk = imu_list[i - W_samples//2 : i + W_samples//2]
        gyros = np.array([g for _,_,g in chunk])
        if np.linalg.norm(gyros, axis=1).max() > max_omega:
            continue
        accs = np.array([a for _,a,_ in chunk])
        windows.append((chunk[0][0], chunk[-1][0], accs.mean(axis=0), accs))
    return windows

def estimate_imu_horizontal_dirs(windows, g_hat_imu, min_score=0.05):
    """
    For each window, compute horizontal acceleration direction in IMU frame.
    Returns list of (t_mid, dir_imu_h) with non-trivial motion.
    """
    dirs = []
    for t_s, t_e, mean_acc, accs in windows:
        # Gravity magnitude estimated from static mean
        g_mag = np.linalg.norm(mean_acc)
        a_corr = accs - g_hat_imu * g_mag          # remove gravity
        # Project to horizontal plane in IMU
        a_h = a_corr - g_hat_imu * (a_corr @ g_hat_imu)[:,None]
        dir_h = a_h.mean(axis=0)
        score = float(np.linalg.norm(dir_h))
        if score > min_score:
            dirs.append((0.5*(t_s+t_e), dir_h / score, score))
    return dirs

def range_gradient_motion_dir(scan1, scan2, n_bins=72):
    """
    Estimate horizontal motion direction from azimuthal range changes.

    For a robot translating by d in direction θ₀, the range change is:
        Δr(θ) ≈ -d·cos(θ - θ₀)
    Fit Δr = a·cos(θ) + b·sin(θ), then θ₀ = atan2(-b, -a).

    Returns (dir_2d_lidar, confidence_r2) or (None, 0) if inconclusive.
    """
    # Use horizontally-near points only (flat slice around sensor height)
    for pts in (scan1, scan2):
        if len(pts) < 50:
            return None, 0.0
    s1 = scan1[np.abs(scan1[:,2]) < 1.5]
    s2 = scan2[np.abs(scan2[:,2]) < 1.5]
    if len(s1) < 50 or len(s2) < 50:
        return None, 0.0

    bin_edges = np.linspace(-np.pi, np.pi, n_bins + 1)
    az1 = np.arctan2(s1[:,1], s1[:,0]);  r1 = np.linalg.norm(s1[:,:2], axis=1)
    az2 = np.arctan2(s2[:,1], s2[:,0]);  r2 = np.linalg.norm(s2[:,:2], axis=1)

    dr, az_c, valid = [], [], []
    for i in range(n_bins):
        lo, hi = bin_edges[i], bin_edges[i+1]
        m1 = (az1 >= lo) & (az1 < hi)
        m2 = (az2 >= lo) & (az2 < hi)
        if m1.sum() > 3 and m2.sum() > 3:
            dr.append(np.median(r2[m2]) - np.median(r1[m1]))
            az_c.append(0.5*(lo+hi))

    if len(dr) < 20:
        return None, 0.0

    dr   = np.array(dr)
    az_c = np.array(az_c)
    X    = np.column_stack([np.cos(az_c), np.sin(az_c)])
    ab, _, _, _ = np.linalg.lstsq(X, dr, rcond=None)
    a, b = ab

    # θ₀ = atan2(-b, -a)
    theta0 = np.arctan2(-b, -a)
    motion_2d = np.array([np.cos(theta0), np.sin(theta0)])

    pred   = X @ ab
    ss_res = float(((dr - pred)**2).sum())
    ss_tot = float(((dr - dr.mean())**2).sum())
    r2_fit = max(0.0, 1.0 - ss_res / ss_tot) if ss_tot > 1e-10 else 0.0

    return motion_2d, r2_fit

def get_scan_at(cloud_list_ts, t_query, dt=0.06):
    """Nearest scan to t_query within ±dt, or None."""
    best_t, best_pts = None, None
    for t, pts in cloud_list_ts:
        if abs(t - t_query) <= dt:
            if best_t is None or abs(t - t_query) < abs(best_t - t_query):
                best_t, best_pts = t, pts
    return best_pts

def score_yaw_translation(R_gravity, g_lidar, g_imu, imu_list, cloud_list_ts):
    """
    Score yaw candidates (0/90/180/270°) using range-gradient motion direction.

    During straight-line motion the range change Δr(θ) = -d·cos(θ - θ₀)
    gives a well-defined motion direction in the LiDAR frame.  The IMU
    horizontal acceleration direction gives the same in the IMU frame.
    The correct yaw maximises cos-similarity between the two.

    Returns (best_yaw_deg, R_best, scores_dict, conclusive_bool)
    """
    g_hat_l = g_lidar / np.linalg.norm(g_lidar)
    g_hat_i = g_imu   / np.linalg.norm(g_imu)
    t0 = imu_list[0][0]

    print("    Mencari window gerak lurus...")
    windows = find_imu_motion_windows(imu_list, t0,
                                      max_omega=0.20, min_dt=0.15,
                                      search_start=3.0, search_end=60.0)
    print(f"    Kandidat window IMU: {len(windows)}")

    imu_dirs = estimate_imu_horizontal_dirs(windows, g_hat_i, min_score=0.05)
    print(f"    Window dengan gerak horizontal IMU: {len(imu_dirs)}")

    # For each IMU window, compute range-gradient motion direction in LiDAR
    pairs = []   # (dir_lidar_h [2D in horizontal plane], dir_imu_h [3D], weight)
    used  = 0
    for t_mid, dir_imu_h, score_imu in imu_dirs:
        # Pick two scans ~0.3s apart centred on the window
        s1 = get_scan_at(cloud_list_ts, t_mid - 0.15)
        s2 = get_scan_at(cloud_list_ts, t_mid + 0.15)
        if s1 is None or s2 is None:
            continue

        motion_2d, r2_fit = range_gradient_motion_dir(s1, s2)
        if motion_2d is None or r2_fit < 0.10:
            continue
        used += 1

        # Embed 2D LiDAR motion into 3D horizontal plane (perpendicular to g_lidar)
        # Build orthonormal horizontal basis {e1, e2} in LiDAR frame
        ref = np.array([0., 0., 1.])
        if abs(g_hat_l @ ref) > 0.9:
            ref = np.array([1., 0., 0.])
        e1 = np.cross(g_hat_l, ref);  e1 /= np.linalg.norm(e1)
        e2 = np.cross(g_hat_l, e1);   e2 /= np.linalg.norm(e2)
        # motion_2d is [cos,sin] in the LiDAR XY plane (around sensor z axis)
        # Map to the gravity-perpendicular plane via (x,y) → e_x, e_y of LiDAR frame
        # For UTLiDAR the azimuth is in the XY plane, so the horizontal basis IS [1,0,0],[0,1,0]
        dir_lidar_3d = motion_2d[0]*np.array([1.,0.,0.]) + motion_2d[1]*np.array([0.,1.,0.])
        dir_lidar_h  = _project_horizontal(dir_lidar_3d, g_hat_l)
        if dir_lidar_h is None:
            continue

        weight = score_imu * r2_fit
        pairs.append((dir_lidar_h, dir_imu_h, weight))

    print(f"    Pasangan range-gradient valid: {used} → digunakan: {len(pairs)}")

    if len(pairs) < 3:
        print("    [WARN] Terlalu sedikit pasangan — tidak konklusif")
        return None, None, {}, False

    # Score each yaw candidate via weighted cosine similarity
    scores   = {d: 0.0 for d in [0, 90, 180, 270]}
    total_w  = sum(w for _,_,w in pairs)
    for dir_lidar_h, dir_imu_h, w in pairs:
        for yaw_deg in [0, 90, 180, 270]:
            R_yaw  = Rot.from_rotvec(np.radians(yaw_deg) * g_hat_l).as_matrix()
            R_cand = R_gravity @ R_yaw
            dir_in_imu = R_cand @ dir_lidar_h
            dir_in_imu_h = _project_horizontal(dir_in_imu, g_hat_i)
            if dir_in_imu_h is None:
                continue
            scores[yaw_deg] += (w / total_w) * float(dir_in_imu_h @ dir_imu_h)

    for yaw_deg in [0, 90, 180, 270]:
        print(f"    yaw={yaw_deg:3d}°  weighted_cos = {scores[yaw_deg]:+.3f}")

    sorted_scores = sorted(scores.values(), reverse=True)
    best_yaw   = max(scores, key=scores.get)
    margin     = sorted_scores[0] - sorted_scores[1]
    # 0° and 180° are anti-correlated; same for 90° and 270°.
    # margin > 0.08 with many pairs gives clear discrimination.
    conclusive = (margin > 0.08) and (scores[best_yaw] > 0.0)

    if conclusive:
        print(f"    → Konklusif: yaw={best_yaw}°  margin={margin:.3f}")
    else:
        print(f"    → Tidak konklusif (margin={margin:.3f}) — fallback ke prior")

    R_best = R_gravity @ Rot.from_rotvec(np.radians(best_yaw) * g_hat_l).as_matrix()
    return best_yaw, R_best, scores, conclusive

# ─────────────────────────────────────────────────────────────────────────────
# Verifikasi
# ─────────────────────────────────────────────────────────────────────────────

def verify(R, g_lidar, g_imu):
    g_mapped = R @ g_lidar
    err = np.degrees(np.arccos(np.clip(g_mapped @ g_imu, -1, 1)))
    print(f"    Gravity mapping error: {err:.3f}°  (target ~0°)")
    euler = Rot.from_matrix(R).as_euler('xyz', degrees=True)
    print(f"    Euler xyz (roll/pitch/yaw): {euler.round(2)}°")
    if not np.allclose(R @ R.T, np.eye(3), atol=1e-5):
        print("    [WARN] Matrix bukan SO(3)!")

# ─────────────────────────────────────────────────────────────────────────────
# Update YAML
# ─────────────────────────────────────────────────────────────────────────────

def update_yaml(path, R):
    r = R.flatten()
    new_R = (f"[ {r[0]:.6f}, {r[1]:.6f}, {r[2]:.6f},\n"
             f"                           {r[3]:.6f}, {r[4]:.6f}, {r[5]:.6f},\n"
             f"                           {r[6]:.6f}, {r[7]:.6f}, {r[8]:.6f} ]")
    with open(path) as f:
        txt = f.read()
    txt = re.sub(
        r'extrinsic_R:.*?(?=\n\s*\n|\n\s*[a-z_])',
        f'extrinsic_R: {new_R}', txt, flags=re.DOTALL)
    txt = re.sub(r'extrinsic_est_en:\s*\w+', 'extrinsic_est_en: true', txt)
    with open(path,'w') as f:
        f.write(txt)
    print(f"[OK] Updated: {path}")

# ─────────────────────────────────────────────────────────────────────────────
# Main
# ─────────────────────────────────────────────────────────────────────────────

def main():
    print("="*62)
    print("  LiDAR-IMU Extrinsic Calibration (Offline)")
    print("="*62)

    # ── Load bag ──────────────────────────────────────────────────────────────
    print("\n[Load bag...]")
    imu_rows, lid_rows = load_bag(BAG)

    imu_list = []
    for row in imu_rows:
        try:
            t, acc, gyro = parse_imu(row[0])
            if np.isfinite(acc).all() and np.linalg.norm(acc) < 50:
                imu_list.append((t, acc, gyro))
        except Exception: pass
    print(f"  IMU: {len(imu_list)} samples  "
          f"t=[{imu_list[0][0]:.1f}..{imu_list[-1][0]:.1f}]")

    cloud_list    = []   # xyz only, for RANSAC
    cloud_list_ts = []   # (t, xyz) for yaw scoring
    for row in lid_rows:
        try:
            t, xyz = parse_cloud_xyz(row[0])
            ok = np.isfinite(xyz).all(axis=1) & (np.linalg.norm(xyz,axis=1)>0.3)
            if ok.sum() > 100:
                cloud_list.append(xyz[ok])
                cloud_list_ts.append((t, xyz[ok]))
        except Exception: pass
    print(f"  LiDAR: {len(cloud_list)} scans  "
          f"t=[{cloud_list_ts[0][0]:.1f}..{cloud_list_ts[-1][0]:.1f}]")

    # ── Step 1: Gravity ───────────────────────────────────────────────────────
    print("\n[1] Gravity dari IMU (periode diam)...")
    g_imu = find_gravity(imu_list)
    print(f"    g_imu  = {g_imu.round(4)}")

    # ── Step 2: Ground plane ─────────────────────────────────────────────────
    print("\n[2] Ground plane RANSAC dari 15 scan pertama...")
    floor_pts = np.vstack(cloud_list[:15])
    z20 = np.percentile(floor_pts[:,2], 20)
    floor_pts = floor_pts[floor_pts[:,2] < z20 + 0.4]
    g_lidar = fit_ground_ransac(floor_pts)
    print(f"    g_lidar = {g_lidar.round(4)}")

    # ── Step 3: Gravity alignment (fixes roll + pitch) ────────────────────────
    print("\n[3] Gravity alignment rotation...")
    R_gravity = rotation_from_to(g_lidar, g_imu)
    err = np.degrees(np.arccos(np.clip((R_gravity @ g_lidar) @ g_imu, -1, 1)))
    print(f"    Alignment error: {err:.4f}°")

    # ── Step 4: Yaw via translation matching ──────────────────────────────────
    print("\n[4] Yaw determination via translational motion matching...")
    best_yaw, R_yaw_best, scores, conclusive = score_yaw_translation(
        R_gravity, g_lidar, g_imu, imu_list, cloud_list_ts)

    if not conclusive:
        # Physics prior: original YAML had ≈180° yaw; gravity alignment
        # also converges to ≈180°. Use it as fallback.
        best_yaw = 180
        g_hat_l  = g_lidar / np.linalg.norm(g_lidar)
        R_yaw_best = R_gravity @ Rot.from_rotvec(np.radians(180)*g_hat_l).as_matrix()
        print(f"    Fallback: yaw=180° (prior dari YAML asli)")

    print(f"\n    → Yaw terpilih = {best_yaw}°")

    # ── Verify ────────────────────────────────────────────────────────────────
    print("\n[5] Verifikasi hasil akhir...")
    verify(R_yaw_best, g_lidar, g_imu)

    # ── Print ─────────────────────────────────────────────────────────────────
    print("\n" + "="*62)
    print("  EXTRINSIC_R  (LiDAR → IMU frame):")
    r = R_yaw_best.flatten()
    print(f"  [ {r[0]:+.6f}, {r[1]:+.6f}, {r[2]:+.6f},")
    print(f"    {r[3]:+.6f}, {r[4]:+.6f}, {r[5]:+.6f},")
    print(f"    {r[6]:+.6f}, {r[7]:+.6f}, {r[8]:+.6f} ]")
    euler = Rot.from_matrix(R_yaw_best).as_euler('xyz', degrees=True)
    print(f"\n  Euler (roll, pitch, yaw) = {euler.round(2)}°")
    print(f"  extrinsic_est_en: true  (FAST-LIO2 fine-tune online)")
    print("="*62)

    # ── Update YAML ───────────────────────────────────────────────────────────
    print("\n[6] Update YAML...")
    update_yaml(YAML, R_yaw_best)

    print("\nJalankan setelah ini:")
    print("  source ~/ros2_ws/install/setup.bash")
    print("  ros2 launch unitree_lio utlidar_lio_bag.launch.py")

if __name__ == '__main__':
    main()
