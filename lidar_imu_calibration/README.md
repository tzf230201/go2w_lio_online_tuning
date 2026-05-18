# LiDAR-IMU Extrinsic Calibration — Unitree Go2W + UTLiDAR L1

Kalibrasi rotasi ekstrinsik R_IL (LiDAR→IMU) menggunakan gravity-constrained 1D search + loop closure metric.

## Hasil terbaik

| Parameter | Nilai |
|-----------|-------|
| yaw_bc | 355° |
| ZYX Euler | yaw=-6.22°, pitch=+23.19°, roll=+8.83° |
| Loop closure error | **0.154 m** (dari 3716 m sebelumnya) |
| acc_cov | 10.0 (wajib untuk quadruped bounding gait) |

## Struktur folder

```
lidar_imu_calibration/
├── scripts/
│   ├── search_yaw_coarse.sh       # Step 1: coarse search 30° step (12 kandidat, ~15 menit)
│   ├── search_yaw_fine.sh         # Step 2: fine search 5° step (15 kandidat, ~18 menit)
│   ├── apply_best_extrinsic.py    # Step 3: apply hasil ke YAML
│   ├── find_best_extrinsic.py     # Script pencarian otomatis lengkap
│   ├── calibrate_extrinsic.py     # Utilitas kalkulasi matriks R
│   ├── run_lio_bag.sh             # Jalankan FAST-LIO2 + bag manual
│   └── setup_fastlio.sh           # Setup environment FAST-LIO2
├── results/
│   ├── extrinsic_candidates.txt   # Kandidat dari coarse search
│   └── yaw_fine_results.txt       # Hasil fine search (yaw_bc=355° terbaik)
└── paper/
    └── paper_draft.md             # Draft paper IEEE RA-L/IROS
```

## Cara pakai (kalibrasi ulang)

```bash
# Step 1: Coarse search (opsional jika sudah tahu region)
bash scripts/search_yaw_coarse.sh

# Step 2: Fine search di sekitar hasil terbaik coarse
bash scripts/search_yaw_fine.sh

# Step 3: Apply eksrinsik terbaik ke YAML
python3 scripts/apply_best_extrinsic.py 355
```

## Parameter kunci

- **G_IMU** = [0.2707, 0.0001, 0.9627] — arah gravitasi di frame IMU (dari static data)
- **G_LIDAR** = [-0.1318, 0.1812, 0.9746] — arah gravitasi di frame LiDAR
- **yaw_bc** = parameter tunggal yang dikalibrasi (rotasi di sekitar sumbu gravitasi)
- **acc_cov = 10.0** — wajib untuk robot dengan bounding gait (default 0.1 akan diverge)

## YAML config

```
/home/apon/ros2_ws/src/unitree_lio/config/utlidar_fastlio.yaml   ← odometry
/home/apon/ros2_ws/src/unitree_lio/config/utlidar_mapping.yaml   ← mapping + PCD save
```
