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

## 2. Create the workspace and clone this repository
```bash
mkdir -p ~/wipro_ws/src
git clone https://github.com/JaisonJose241/wipro.git ~/wipro_ws/src
cd ~/wipro_ws
rosdep install --from-paths src --ignore-src -r -y
```

## 3. Build and run
```bash
cd ~/wipro_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch retail_bringup ur5e_world.launch.py   #
```
Optional launch argument: `perception:=stub` (default) selects the item detector.

## 4. Verify (in a new terminal)
```bash
source ~/wipro_ws/install/setup.bash
ros2 control list_controllers
ros2 service call /detect_items retail_interfaces/srv/DetectItems "{names: ['cereal_box']}"
```
- `joint_state_broadcaster` and `scaled_joint_trajectory_controller` should both be active.
- The service call should return the cereal box pose (`success: true`).
- In RViz, drag the marker and click Plan & Execute; the arm should move in Gazebo.

## Credits
- pymoveit2 by Andrej with commit ID: `9359b833671efacb9c84b880a729842c78f2a703`.
- Camera mesh: Intel RealSense D435 model from realsense-ros.