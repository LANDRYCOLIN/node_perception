#!/bin/bash
# ==============================================
# by Colin (2025-10)
# ==============================================

# ---- 配置部分 ----
# 工作区路径
WORKSPACE=~/26prediction/minpkg

# 目标包和节点
PKG_NAME=rm_vehicle_perception
LAUNCH_FILE=detect_mp4.launch.py

# 视频文件路径（可自行修改）
VIDEO_PATH=$WORKSPACE/$PKG_NAME/test.mp4

# 检测模式：dummy / dnn
DETECTOR=dummy

# ---- 环境加载 ----
echo "[INFO] Sourcing ROS 2 Humble..."
source /opt/ros/humble/setup.bash

echo "[INFO] Sourcing workspace setup..."
source $WORKSPACE/install/setup.bash

# ---- 路径检测 ----
if [ ! -f "$VIDEO_PATH" ]; then
    echo "[ERROR] Video file not found at: $VIDEO_PATH"
    echo "请检查路径是否正确。"
    exit 1
fi

# ---- 启动节点 ----
echo "[INFO] Launching rm_vehicle_perception..."
ros2 launch $PKG_NAME $LAUNCH_FILE video_path:=$VIDEO_PATH detector:=$DETECTOR
