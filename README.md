## Overview
| Gazebo world | Camera frame with detections |
|---|---|
| ![Gazebo world](world.png) | ![Annotated camera frame](frame.png) |

**Left:** the UR5e arm, a shelf of items, a tote on a table and the shelf camera on its pole.
**Right:** the shelf camera's view, with each item boxed and labelled with its detection confidence.

## 1. Install dependencies
```bash
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-py-trees ros-jazzy-ur \
  ros-jazzy-ur-simulation-gz ros-jazzy-moveit ros-jazzy-ros2controlcli \
  python3-colcon-common-extensions python3-rosdep git
sudo rosdep init || true
rosdep update
source /opt/ros/jazzy/setup.bash
```

Ollama (local LLM for text orders; optional, a keyword fallback is used without it):
```bash
curl -fsSL https://ollama.com/install.sh | sh
ollama pull qwen2.5:1.5b
```

## 2. Create the workspace and clone this repository
```bash
mkdir -p ~/wipro_ws/src
# for camera outside arm, use (earlier submission and looks same as image):
# git clone -b backup1 https://github.com/JaisonJose241/wipro.git ~/wipro_ws/src
# for on wrist camera use (latest, image might differ, as I am using now on wrist realsense):
git clone https://github.com/JaisonJose241/wipro.git ~/wipro_ws/src 
cd ~/wipro_ws
rosdep install --from-paths src --ignore-src -r -y
pip install --break-system-packages -r src/requirements.txt
```

## 3. Build and run
```bash
cd ~/wipro_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch retail_bringup ur5e_world.launch.py
```

## 4. Verify (in a new terminal)
```bash
source ~/wipro_ws/install/setup.bash
ros2 control list_controllers
ros2 service call /detect_items retail_interfaces/srv/DetectItems "{names: ['gift']}"
```
- `joint_state_broadcaster` and `scaled_joint_trajectory_controller` should both be active.
- The service call should return the gift pose (`success: true`).
- In RViz, drag the marker and click Plan & Execute; the arm should move in Gazebo.

## 5. Send an order (in a new terminal)
```bash
# wait for already detached messgaes in the other terminal
source ~/wipro_ws/install/setup.bash
ros2 topic pub --once /order retail_interfaces/msg/Order "{order_id: 1, items: ['can'], text: ''}"
ros2 topic pub --once /order_text std_msgs/msg/String "{data: 'I want a gift'}"
ros2 topic echo /order_status
ros2 topic echo /order
```
Items: `can`, `chips`, `chocolate`, `gift`, `soap`.

## Credits
- pymoveit2 by Andrej Orsula (BSD-3-Clause), commit `9359b833671efacb9c84b880a729842c78f2a703`.
- Camera mesh: Intel RealSense D435 model from realsense-ros (Apache 2.0).
- Item meshes: YCB object set (Google 16k scans).