#!/usr/bin/env python3
"""
find_best_extrinsic.py
======================
Mencari yaw ekstrinsik terbaik secara otomatis dengan loop closure.

Cara kerja:
  Untuk setiap kandidat yaw (0/90/180/270°):
    1. Tulis extrinsic_R ke YAML
    2. Launch FAST-LIO2 (tanpa rviz, sim_time)
    3. Play bag pada rate tinggi (default 2x)
    4. Rekam odometry pertama & terakhir
    5. Hitung loop closure error (jarak end→start)
  Kandidat dengan error terkecil = ekstrinsik terbaik.
  YAML diupdate dengan kandidat terbaik + extrinsic_est_en: true.

Penggunaan:
  python3 find_best_extrinsic.py              # rate 2x, test 180/0/90/270°
  python3 find_best_extrinsic.py --rate 3.0   # lebih cepat
  python3 find_best_extrinsic.py --yaws 180 0 # test 2 kandidat saja
"""

import argparse, os, re, signal, subprocess, sys, threading, time
import numpy as np
from scipy.spatial.transform import Rotation as Rot

try:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
except ImportError:
    print("[ERROR] rclpy tidak ditemukan. Jalankan dulu:")
    print("  source /opt/ros/jazzy/setup.bash")
    print("  source ~/ros2_ws/install/setup.bash")
    sys.exit(1)

# ─────────────────────────────────────────────────────────────────────────────
# Config
# ─────────────────────────────────────────────────────────────────────────────
BAG_DIR  = "/home/apon/ros2_ws/unitree_utlidar_lowlevel_bag"
YAML     = "/home/apon/ros2_ws/src/unitree_lio/config/utlidar_fastlio.yaml"
SETUPS   = ["/opt/ros/jazzy/setup.bash",
            "/home/apon/ros2_ws/install/setup.bash"]

# Gravity alignment (dari calibrate_extrinsic.py, fixed)
G_IMU   = np.array([0.2707, 0.0001, 0.9627])
G_LIDAR = np.array([-0.1318, 0.1812, 0.9746])

# ─────────────────────────────────────────────────────────────────────────────
# Extrinsic computation
# ─────────────────────────────────────────────────────────────────────────────

def _rot_from_to(a, b):
    a = a/np.linalg.norm(a); b = b/np.linalg.norm(b)
    c = np.cross(a, b); d = float(a@b)
    s = np.linalg.norm(c)
    if s < 1e-10: return np.eye(3)
    K = np.array([[0,-c[2],c[1]],[c[2],0,-c[0]],[-c[1],c[0],0]])
    return np.eye(3) + K + K@K*((1-d)/(s*s))

def build_candidates(yaw_list):
    R_grav = _rot_from_to(G_LIDAR, G_IMU)
    g_hat  = G_LIDAR / np.linalg.norm(G_LIDAR)
    out = {}
    for yaw in yaw_list:
        R_y = Rot.from_rotvec(np.radians(yaw) * g_hat).as_matrix()
        out[yaw] = R_grav @ R_y
    return out

# ─────────────────────────────────────────────────────────────────────────────
# YAML I/O
# ─────────────────────────────────────────────────────────────────────────────

def _write_yaml(path, R, est_en, pcd_save, blind=None):
    r = R.flatten()
    new_R = (f"[ {r[0]:.6f}, {r[1]:.6f}, {r[2]:.6f},\n"
             f"                           {r[3]:.6f}, {r[4]:.6f}, {r[5]:.6f},\n"
             f"                           {r[6]:.6f}, {r[7]:.6f}, {r[8]:.6f} ]")
    with open(path) as f:
        txt = f.read()
    txt = re.sub(r'extrinsic_R:.*?(?=\n\s*\n|\n\s*[a-z_])',
                 f'extrinsic_R: {new_R}', txt, flags=re.DOTALL)
    txt = re.sub(r'extrinsic_est_en:\s*\w+',
                 f'extrinsic_est_en: {"true" if est_en else "false"}', txt)
    txt = re.sub(r'pcd_save_en:\s*\w+',
                 f'pcd_save_en: {"true" if pcd_save else "false"}', txt)
    if blind is not None:
        txt = re.sub(r'blind:\s*[\d.]+', f'blind: {blind}', txt)
    with open(path, 'w') as f:
        f.write(txt)

def set_test_yaml(R):
    """During search: fixed extrinsic, no PCD save, blind=1.0m to filter robot legs."""
    _write_yaml(YAML, R, est_en=False, pcd_save=False, blind=1.0)

def set_final_yaml(R):
    """After search: enable online refinement + PCD save."""
    _write_yaml(YAML, R, est_en=True, pcd_save=True)
    print(f"[OK] YAML updated (extrinsic_est_en:true, pcd_save:true): {YAML}")

# ─────────────────────────────────────────────────────────────────────────────
# Odometry capture node
# ─────────────────────────────────────────────────────────────────────────────

class OdomCapture(Node):
    def __init__(self):
        super().__init__('odom_capture_eval')
        self.reset()
        self.create_subscription(Odometry, '/Odometry', self._cb, 50)

    def reset(self):
        self.first_pos  = None
        self.last_pos   = None
        self.max_dist   = 0.0
        self.msg_count  = 0
        self.diverged   = False
        self._lock      = threading.Lock()

    def _cb(self, msg):
        p = np.array([msg.pose.pose.position.x,
                      msg.pose.pose.position.y,
                      msg.pose.pose.position.z])
        with self._lock:
            if not np.isfinite(p).all() or np.linalg.norm(p) > 2000:
                self.diverged = True
                return
            if self.first_pos is None:
                self.first_pos = p.copy()
            self.last_pos = p.copy()
            self.msg_count += 1
            d = float(np.linalg.norm(p - self.first_pos))
            if d > self.max_dist:
                self.max_dist = d
            # Early divergence: robot walks in ~10m area, >100m is clearly wrong
            if self.msg_count > 50 and d > 100:
                self.diverged = True

    def loop_error(self):
        with self._lock:
            if self.diverged:
                return float('inf')
            if self.first_pos is None or self.last_pos is None:
                return float('inf')
            if self.msg_count < 20:
                return float('inf')
            return float(np.linalg.norm(self.last_pos - self.first_pos))

    def is_moving(self):
        with self._lock:
            return self.max_dist > 0.3 and self.msg_count > 30

# ─────────────────────────────────────────────────────────────────────────────
# Process helpers
# ─────────────────────────────────────────────────────────────────────────────

def _source_cmd():
    return ' && '.join(f'. {s}' for s in SETUPS)

def _popen(cmd_str):
    full = f'bash -c "{_source_cmd()} && {cmd_str}"'
    return subprocess.Popen(
        full, shell=True,
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        preexec_fn=os.setsid,
    )

def _kill(proc):
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        proc.wait(timeout=3)
    except Exception:
        pass
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
    except Exception:
        pass
    try:
        proc.kill()
    except Exception:
        pass
    # Nuclear option: pkill by name to catch any orphans
    subprocess.run('pkill -9 -f fastlio_mapping 2>/dev/null || true',
                   shell=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    subprocess.run('pkill -9 -f "ros2 bag play" 2>/dev/null || true',
                   shell=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.0)

# ─────────────────────────────────────────────────────────────────────────────
# One candidate test
# ─────────────────────────────────────────────────────────────────────────────

def _daemon_restart():
    """Kill all stale fastlio processes, restart ROS2 daemon for clean state."""
    # Hard-kill any leftover fastlio instances (stale ones corrupt /Odometry)
    subprocess.run('pkill -9 -f fastlio_mapping 2>/dev/null || true',
                   shell=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    subprocess.run('pkill -9 -f "ros2 bag play" 2>/dev/null || true',
                   shell=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(2.0)  # let kernel reclaim PIDs
    for cmd in ['ros2 daemon stop 2>/dev/null || true',
                'sleep 1',
                'ros2 daemon start 2>/dev/null || true']:
        subprocess.run(
            f'bash -c ". {SETUPS[0]} && {cmd}"',
            shell=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.0)

def run_candidate(yaw, R, odom_node, rate, init_wait=5.0, diverge_limit=100.0):
    """
    Launch FAST-LIO2 + bag play for one yaw candidate.

    No use_sim_time / no --clock:
      FAST-LIO2 synchronises IMU↔LiDAR by header.stamp (original bag timestamps),
      not wall clock. Removing sim_time avoids the race where /clock arrives
      AFTER the first sensor messages, causing immediate timestamp confusion.

    Returns (loop_closure_error_m, n_odometry_messages, max_displacement_m).
    """
    odom_node.reset()

    # Fresh daemon + clear YAML (pcd_save off, fixed extrinsic)
    _daemon_restart()
    set_test_yaml(R)

    # Launch FAST-LIO2 — header.stamp based sync, no sim_time
    lio_proc = _popen(
        f"ros2 run fast_lio fastlio_mapping --ros-args --params-file {YAML}"
    )

    print(f"    Inisialisasi FAST-LIO2 ({init_wait:.0f}s) ...", end='', flush=True)
    time.sleep(init_wait)
    print(" ready")

    # Bag play without --clock (avoid sim_time mismatch)
    bag_proc = _popen(f"ros2 bag play -r {rate} {BAG_DIR}")

    bag_dur_sec = 57.0 / rate
    deadline    = time.time() + bag_dur_sec + 15.0
    print(f"    Bag play (rate={rate}x, est ~{bag_dur_sec:.0f}s) ...", end='', flush=True)

    while bag_proc.poll() is None and time.time() < deadline:
        with odom_node._lock:
            div  = odom_node.diverged
        if div:
            print(f" [DIVERGED >{diverge_limit:.0f}m]", end='', flush=True)
            _kill(bag_proc)
            break
        time.sleep(0.5)

    if bag_proc.poll() is None:
        _kill(bag_proc)
    print(f" done ({odom_node.msg_count} msgs)")

    time.sleep(2.0)  # Let last odometry arrive

    error  = odom_node.loop_error()
    n_msgs = odom_node.msg_count
    max_d  = odom_node.max_dist

    _kill(lio_proc)
    time.sleep(2.0)

    if not odom_node.is_moving():
        print(f"    [WARN] max_disp={max_d:.2f}m / {n_msgs} msgs — "
              "FAST-LIO2 mungkin tidak terhubung ke bag")

    return error, n_msgs, max_d

# ─────────────────────────────────────────────────────────────────────────────
# Main
# ─────────────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--rate', type=float, default=1.5,
                        help='Kecepatan bag play (1=realtime, 1.5=1.5x, 2=2x). '
                             'Default: 1.5 (aman). Max disarankan: 2.0')
    parser.add_argument('--yaws', nargs='+', type=int,
                        default=[180, 0, 270, 90],
                        help='Kandidat yaw yang ditest (deg). Default: 180 0 270 90')
    parser.add_argument('--init-wait', type=float, default=5.0,
                        help='Detik tunggu FAST-LIO2 init. Default: 5')
    args = parser.parse_args()

    print("=" * 62)
    print("  Extrinsic Yaw Search via Loop Closure Error")
    print(f"  Rate: {args.rate}x  |  Candidates: {args.yaws}°")
    est_time = len(args.yaws) * (57.0/args.rate + args.init_wait + 10)
    print(f"  Estimasi waktu total: ~{est_time:.0f}s")
    print("=" * 62)

    candidates = build_candidates(args.yaws)
    for yaw, R in candidates.items():
        e = Rot.from_matrix(R).as_euler('xyz', degrees=True)
        print(f"  yaw={yaw:3d}°  Euler=[{e[0]:+.1f},{e[1]:+.1f},{e[2]:+.1f}]°")

    # Start rclpy spinner
    rclpy.init()
    odom_node = OdomCapture()
    executor  = SingleThreadedExecutor()
    executor.add_node(odom_node)
    spin_th = threading.Thread(target=executor.spin, daemon=True)
    spin_th.start()

    results = {}

    try:
        for yaw in args.yaws:
            R = candidates[yaw]
            e = Rot.from_matrix(R).as_euler('xyz', degrees=True)
            print(f"\n{'─'*62}")
            print(f"  [Testing] yaw={yaw}°  "
                  f"Euler=[{e[0]:+.1f},{e[1]:+.1f},{e[2]:+.1f}]°")

            err, n_msgs, max_d = run_candidate(
                yaw, R, odom_node, args.rate, args.init_wait)

            results[yaw] = err
            tag = "diverged" if err == float('inf') else f"{err:.3f}m"
            print(f"  → Loop closure error: {tag}  "
                  f"(max_disp={max_d:.2f}m, msgs={n_msgs})")

    except KeyboardInterrupt:
        print("\n[ABORT] Dihentikan oleh user")

    # ── Results ───────────────────────────────────────────────────────────────
    print(f"\n{'='*62}")
    print("  HASIL LOOP CLOSURE:")
    valid = {y: e for y, e in results.items() if e < 1e9}
    best_yaw = min(valid, key=valid.get) if valid else None

    for yaw in args.yaws:
        if yaw not in results:
            tag = "tidak ditest"
        elif results[yaw] >= 1e9:
            tag = "DIVERGED ✗"
        else:
            tag = f"{results[yaw]:.3f} m"
            if yaw == best_yaw:
                tag += "  ← TERBAIK ✓"
        print(f"  yaw={yaw:3d}°:  {tag}")

    if best_yaw is not None:
        best_R = candidates[best_yaw]
        best_e = Rot.from_matrix(best_R).as_euler('xyz', degrees=True)
        print(f"\n  TERPILIH: yaw={best_yaw}°")
        print(f"  Euler = [{best_e[0]:+.2f}, {best_e[1]:+.2f}, {best_e[2]:+.2f}]°")
        r = best_R.flatten()
        print(f"  extrinsic_R: [{r[0]:+.6f}, {r[1]:+.6f}, {r[2]:+.6f},")
        print(f"                {r[3]:+.6f}, {r[4]:+.6f}, {r[5]:+.6f},")
        print(f"                {r[6]:+.6f}, {r[7]:+.6f}, {r[8]:+.6f}]")
        print()
        set_final_yaml(best_R)
        print("\nJalankan dengan ekstrinsik terbaik:")
        print("  ros2 launch unitree_lio utlidar_lio_bag.launch.py")
    else:
        print("\n  [ERROR] Semua kandidat diverged. Periksa instalasi FAST-LIO2.")
        print("  Coba jalankan manual dulu:")
        print("  ros2 launch unitree_lio utlidar_lio_bag.launch.py")

    executor.shutdown()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
