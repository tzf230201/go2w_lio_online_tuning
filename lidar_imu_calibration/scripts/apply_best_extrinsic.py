#!/usr/bin/env python3
"""Apply the best extrinsic found from search to YAML (production settings)."""
import sys, re, os
import numpy as np
from scipy.spatial.transform import Rotation as Rot

G_IMU   = np.array([0.2707, 0.0001, 0.9627])
G_LIDAR = np.array([-0.1318, 0.1812, 0.9746])
YAML = "/home/apon/ros2_ws/src/unitree_lio/config/utlidar_fastlio.yaml"

def rot_from_to(a, b):
    a=a/np.linalg.norm(a); b=b/np.linalg.norm(b)
    c=np.cross(a,b); d=float(a@b); s=np.linalg.norm(c)
    if s<1e-10: return np.eye(3)
    K=np.array([[0,-c[2],c[1]],[c[2],0,-c[0]],[-c[1],c[0],0]])
    return np.eye(3)+K+K@K*((1-d)/(s*s))

def build_R(yaw_bc):
    R_grav = rot_from_to(G_LIDAR, G_IMU)
    g_hat  = G_LIDAR / np.linalg.norm(G_LIDAR)
    R_y = Rot.from_rotvec(np.radians(yaw_bc) * g_hat).as_matrix()
    return R_grav @ R_y

def update_yaml(R, est_en=True, runtime_log=False):
    r = R.flatten()
    zyx = Rot.from_matrix(R).as_euler('ZYX', degrees=True)
    new_R = (f"[ {r[0]:.6f}, {r[1]:.6f}, {r[2]:.6f},\n"
             f"                           {r[3]:.6f}, {r[4]:.6f}, {r[5]:.6f},\n"
             f"                           {r[6]:.6f}, {r[7]:.6f}, {r[8]:.6f} ]")
    with open(YAML) as f:
        txt = f.read()
    txt = re.sub(r'extrinsic_R:.*?(?=\n\s*\n|\n\s*[a-z_])',
                 f'extrinsic_R: {new_R}', txt, flags=re.DOTALL)
    txt = re.sub(r'extrinsic_est_en:\s*\w+',
                 f'extrinsic_est_en: {"true" if est_en else "false"}', txt)
    txt = re.sub(r'runtime_pos_log_enable:\s*\w+',
                 f'runtime_pos_log_enable: {"true" if runtime_log else "false"}', txt)
    with open(YAML, 'w') as f:
        f.write(txt)
    print(f"YAML updated:")
    print(f"  extrinsic_R (ZYX): yaw={zyx[0]:.2f}° pitch={zyx[1]:.2f}° roll={zyx[2]:.2f}°")
    print(f"  extrinsic_est_en: {est_en}")
    print(f"  runtime_pos_log_enable: {runtime_log}")
    print(f"  R = {R.tolist()}")

# Usage: python3 apply_best_extrinsic.py <yaw_bc>
# Best found: yaw_bc=355 → loop closure 0.154m
best_yaw_bc = float(sys.argv[1]) if len(sys.argv) > 1 else 355.0
R = build_R(best_yaw_bc)

print(f"Applying best extrinsic: yaw_bc={best_yaw_bc}°")
print(f"  Check R*G_LIDAR = G_IMU: {R @ G_LIDAR} ≈ {G_IMU}")
print(f"  Difference: {np.linalg.norm(R @ G_LIDAR - G_IMU):.8f}")

update_yaml(R, est_en=True, runtime_log=False)
print("\nDone! YAML updated with best extrinsic (production settings).")
print("  - extrinsic_est_en: true (online refinement enabled)")
print("  - runtime_pos_log_enable: false (production, no debug log)")
