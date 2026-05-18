#!/bin/bash
# =============================================================================
# Jalankan FAST-LIO2 LIO + Replay bag Unitree Go2W UTLiDAR
# =============================================================================

WS=/home/apon/ros2_ws
BAG=$WS/unitree_utlidar_lowlevel_bag

source /opt/ros/jazzy/setup.bash
source $WS/install/setup.bash

echo "============================================"
echo " Unitree Go2W UTLiDAR LIO"
echo " Bag: $BAG"
echo "============================================"

ros2 launch unitree_lio utlidar_lio_bag.launch.py bag_path:=$BAG
