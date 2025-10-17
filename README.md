# rm_vehicle_perception

## 依赖安装
```bash
sudo apt update
sudo apt install -y ros-humble-cv-bridge ros-humble-image-transport libopencv-dev

cd ~/ros2_ws/src
git clone <this_repo_or_copy>
cd ..
colcon build --packages-select rm_vehicle_perception
source install/setup.bash

ros2 launch rm_vehicle_perception detect_mp4.launch.py \
  video_path:=/path/to/your.mp4 detector:=dummy

# 任选一种查看方式
rqt
# 或
sudo apt install ros-humble-image-view
ros2 run image_view image_view --ros-args -r image:=/detector_tracker_node/debug/image

source install/setup.bash
ros2 launch rm_vehicle_perception detect_mp4.launch.py \
  video_path:=/home/colin/26prediction/minpkg/rm_vehicle_perception/test.mp4 \
  detector:=dummy

cd ~/26prediction/minpkg/rm_vehicle_perception
./run_vehicle_perception.sh
