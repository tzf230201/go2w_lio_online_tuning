#!/bin/bash
# Fine-grained yaw search dengan step 5° di sekitar kandidat terbaik coarse search
# Default: cek sekitar yaw_bc=325-355° dan 0-25° (region terbaik dari coarse)
# Output: results/yaw_fine_results.txt
#
# Usage:
#   bash search_yaw_fine.sh            # rate=1.0
#   bash search_yaw_fine.sh 0.5        # rate=0.5 (lebih lambat)
set -e

YAML="/home/apon/ros2_ws/src/unitree_lio/config/utlidar_fastlio.yaml"
BAG="/home/apon/ros2_ws/unitree_utlidar_lowlevel_bag"
LOG_PRE="/home/apon/ros2_ws/src/FAST_LIO/Log/mat_pre.txt"
RESULTS="$(dirname "$0")/../results/yaw_fine_results.txt"
RATE="${1:-1.0}"

. /opt/ros/jazzy/setup.bash
. /home/apon/ros2_ws/install/setup.bash

python3 - <<'PYEOF'
import numpy as np
from scipy.spatial.transform import Rotation as Rot

G_IMU   = np.array([0.2707, 0.0001, 0.9627])
G_LIDAR = np.array([-0.1318, 0.1812, 0.9746])

def rot_from_to(a, b):
    a=a/np.linalg.norm(a); b=b/np.linalg.norm(b)
    c=np.cross(a,b); d=float(a@b); s=np.linalg.norm(c)
    if s<1e-10: return np.eye(3)
    K=np.array([[0,-c[2],c[1]],[c[2],0,-c[0]],[-c[1],c[0],0]])
    return np.eye(3)+K+K@K*((1-d)/(s*s))

R_grav=rot_from_to(G_LIDAR,G_IMU)
g_hat=G_LIDAR/np.linalg.norm(G_LIDAR)

with open("/tmp/ext_fine_candidates.txt","w") as f:
    candidates = [310, 315, 320, 325, 330, 335, 340, 345, 350, 355, 5, 10, 15, 20, 25]
    for yaw_bc in candidates:
        R_y=Rot.from_rotvec(np.radians(yaw_bc)*g_hat).as_matrix()
        R=R_grav@R_y
        r=R.flatten()
        zyx=Rot.from_matrix(R).as_euler('ZYX',degrees=True)
        f.write(f"{yaw_bc} {zyx[0]:.1f} " + " ".join(f"{x:.6f}" for x in r) + "\n")
        print(f"yaw_bc={yaw_bc:3d}°  ZYX_yaw={zyx[0]:+6.2f}°  pitch={zyx[1]:+6.2f}°  roll={zyx[2]:+6.2f}°")
PYEOF

> "$RESULTS"
echo "yaw_bc  ZYX_yaw  N_scans  end_pos(x,y,z)  dist_from_origin" | tee -a "$RESULTS"
echo "------  -------  -------  ---------------  ----------------" | tee -a "$RESULTS"

while IFS=' ' read -r yaw_bc zyx_yaw r0 r1 r2 r3 r4 r5 r6 r7 r8; do
    echo ""
    echo "============================================================"
    echo "Testing yaw_bc=${yaw_bc}° (ZYX yaw≈${zyx_yaw}°)"
    echo "============================================================"

    pkill -9 -f fastlio_mapping 2>/dev/null || true
    pkill -9 -f "ros2 bag play" 2>/dev/null || true
    sleep 2
    > "$LOG_PRE"

    python3 - $r0 $r1 $r2 $r3 $r4 $r5 $r6 $r7 $r8 <<'PYEOF'
import sys, re
args = sys.argv[1:]
r = [float(x) for x in args]
YAML = "/home/apon/ros2_ws/src/unitree_lio/config/utlidar_fastlio.yaml"
new_R = (f"[ {r[0]:.6f}, {r[1]:.6f}, {r[2]:.6f},\n"
         f"                           {r[3]:.6f}, {r[4]:.6f}, {r[5]:.6f},\n"
         f"                           {r[6]:.6f}, {r[7]:.6f}, {r[8]:.6f} ]")
with open(YAML) as f:
    txt = f.read()
txt = re.sub(r'extrinsic_R:.*?(?=\n\s*\n|\n\s*[a-z_])', f'extrinsic_R: {new_R}', txt, flags=re.DOTALL)
with open(YAML,'w') as f:
    f.write(txt)
print(f"YAML updated: R[0,0]={r[0]:.4f}")
PYEOF

    ros2 run fast_lio fastlio_mapping --ros-args --params-file "$YAML" \
        > "/tmp/flio_yaw${yaw_bc}.txt" 2>&1 &
    FPID=$!
    echo "  PID=$FPID, warmup 6s..."
    sleep 6

    echo "  Playing bag..."
    ros2 bag play -r "$RATE" "$BAG" 2>/dev/null
    echo "  Done."
    sleep 3
    kill -9 "$FPID" 2>/dev/null || true
    pkill -9 -f fastlio_mapping 2>/dev/null || true
    sleep 1

    N=$(wc -l < "$LOG_PRE" 2>/dev/null || echo 0)
    if [ "$N" -eq 0 ]; then
        echo "  [ERROR] mat_pre.txt empty!"
        echo "$yaw_bc  $zyx_yaw  0  (no data)  INF" | tee -a "$RESULTS"
        continue
    fi

    END_LINE=$(tail -1 "$LOG_PRE")
    END=$(echo "$END_LINE" | awk '{printf "t=%.2f pos=(%.3f,%.3f,%.3f)",$1,$5,$6,$7}')
    DIST=$(echo "$END_LINE" | awk '{d=sqrt($5*$5+$6*$6+$7*$7); printf "%.3f",d}')
    GRAV=$(echo "$END_LINE" | awk '{printf "(%.3f,%.3f)",$23,$25}')

    echo "  End: $END | grav=($GRAV) | N=$N | dist=$DIST"
    printf "%-7s %-8s %-8s %-45s %-16s\n" "$yaw_bc" "$zyx_yaw" "$N" "$END" "$DIST" | tee -a "$RESULTS"

done < /tmp/ext_fine_candidates.txt

echo ""
echo "============================================================"
echo "FINE SEARCH RESULTS (sorted by dist):"
echo "============================================================"
tail -n +3 "$RESULTS" | sort -k5 -n | head -5
echo ""
BEST=$(tail -n +3 "$RESULTS" | sort -k5 -n | head -1)
echo "Best candidate: $BEST"
BEST_YAW=$(echo "$BEST" | awk '{print $1}')
echo ""
echo "→ Apply ke YAML: python3 apply_best_extrinsic.py ${BEST_YAW}"
