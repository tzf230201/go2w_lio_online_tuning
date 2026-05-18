#!/bin/bash
# =============================================================================
# Setup FAST-LIO2 untuk Unitree Go2W UTLiDAR LIO
# =============================================================================
# Menjalankan script ini akan:
# 1. Install dependencies sistem
# 2. Clone FAST-LIO2 (ROS2 branch) + ikd-Tree
# 3. Build semua package
# =============================================================================

set -e  # Exit jika ada error

WS=/home/apon/ros2_ws
SRC=$WS/src

echo "============================================"
echo " FAST-LIO2 Setup untuk Unitree Go2W UTLiDAR"
echo "============================================"

# --- 1. Source ROS2 ---
source /opt/ros/jazzy/setup.bash
echo "[OK] ROS2 Jazzy sourced"

# --- 2. Install system dependencies ---
echo ""
echo "[STEP 1] Install dependencies..."
sudo apt-get update -q
sudo apt-get install -y \
    libeigen3-dev \
    libpcl-dev \
    python3-colcon-common-extensions \
    ros-jazzy-pcl-conversions \
    ros-jazzy-pcl-ros \
    ros-jazzy-tf2-sensor-msgs \
    ros-jazzy-tf2-geometry-msgs \
    ros-jazzy-nav-msgs \
    ros-jazzy-visualization-msgs \
    ros-jazzy-rviz2
echo "[OK] Dependencies installed"

# --- 3. Clone ikd-Tree ---
echo ""
echo "[STEP 2] Clone ikd-Tree..."
if [ -d "$SRC/ikd-Tree" ]; then
    echo "  ikd-Tree sudah ada, skip clone"
else
    git clone https://github.com/hku-mars/ikd-Tree.git $SRC/ikd-Tree
    echo "[OK] ikd-Tree cloned"
fi

# --- 4. Clone FAST-LIO2 ---
echo ""
echo "[STEP 3] Clone FAST-LIO2..."
if [ -d "$SRC/FAST_LIO" ]; then
    echo "  FAST_LIO sudah ada, skip clone"
else
    git clone --depth=1 https://github.com/hku-mars/FAST_LIO.git $SRC/FAST_LIO
    cd $SRC/FAST_LIO
    git submodule update --init --recursive
    cd $WS
    echo "[OK] FAST_LIO cloned"
fi

# --- 5. Install ROS2 dependencies via rosdep ---
echo ""
echo "[STEP 4] Install ROS dependencies..."
cd $WS
rosdep install --from-paths src --ignore-src -r -y \
    --skip-keys="fast_lio" 2>/dev/null || true
echo "[OK] ROS dependencies installed"

# --- 6. Build ---
echo ""
echo "[STEP 5] Build workspace..."
cd $WS
colcon build \
    --packages-select fast_lio unitree_lio \
    --cmake-args -DCMAKE_BUILD_TYPE=Release \
    --symlink-install

echo ""
echo "============================================"
echo " Build selesai!"
echo " Jalankan perintah berikut untuk mulai LIO:"
echo ""
echo "   source $WS/install/setup.bash"
echo "   ros2 launch unitree_lio utlidar_lio_bag.launch.py"
echo ""
echo " Atau jalankan script:"
echo "   $WS/run_lio_bag.sh"
echo "============================================"
