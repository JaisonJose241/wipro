## 1. Install dependencies
```bash
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-ur \
  ros-jazzy-ur-simulation-gz ros-jazzy-moveit \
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
ros2 launch retail_bringup ur5e_world.launch.py # this is basic, should run #1st testd
```