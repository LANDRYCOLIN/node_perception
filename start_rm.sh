#!/usr/bin/env bash
# 简单一键启动：识别 + 可视化
# 用法：
#   ./start_rm.sh /path/to/video.mp4                # dummy 模式
#   ./start_rm.sh /path/to/video.mp4 dnn model.onnx # dnn 模式

set -e

# === 基本参数 ===
VIDEO="${1:-}"
DETECTOR="${2:-dummy}"      # dummy | dnn
MODEL="${3:-}"              # dnn 时需要
WORKSPACE="$HOME/26prediction/minpkg"
ROS_SETUP="/opt/ros/humble/setup.bash"
PKG="rm_vehicle_perception"
LAUNCH="detect_mp4.launch.py"
TOPIC="/detector_tracker_node/debug/image"

if [[ -z "$VIDEO" ]]; then
  echo "用法: $0 <video.mp4> [dummy|dnn] [model.onnx]"; exit 1
fi
if [[ "$DETECTOR" == "dnn" && -z "$MODEL" ]]; then
  echo "dnn 模式需要提供模型：$0 <video.mp4> dnn <model.onnx>"; exit 1
fi
[[ -f "$VIDEO" ]] || { echo "找不到视频：$VIDEO"; exit 1; }

# === 加载环境 ===
source "$ROS_SETUP"
source "$WORKSPACE/install/setup.bash"

# === 如果 launch 存在就用 launch（会自动起 image_view），否则手动起两个进程 ===
LAUNCH_PATH="$WORKSPACE/$PKG/launch/$LAUNCH"
if [[ -f "$LAUNCH_PATH" ]]; then
  # 使用 launch（我们之前已改过，会自动启动 image_view）
  ros2 launch "$PKG" "$LAUNCH" \
    video_path:="$VIDEO" \
    detector:="$DETECTOR" \
    model_path:="$MODEL"
else
  # 兜底方案：直接起节点 + image_view（最简单）
  # 先起 image_view（后台）
  ros2 run image_view image_view --ros-args -r image:="$TOPIC" &
  VIEW_PID=$!
  # 再起检测节点（前台）
  ros2 run "$PKG" detector_tracker_node --ros-args \
    -p "video_path:=$VIDEO" \
    -p "detector:=$DETECTOR" \
    -p "model_path:=$MODEL"
  # 结束时顺带关掉 image_view
  kill $VIEW_PID >/dev/null 2>&1 || true
fi
