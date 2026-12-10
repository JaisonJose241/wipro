import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    world = os.path.join(
        get_package_share_directory('retail_bringup'), 'worlds', 'retail_world.sdf')

    # Gazebo + UR5e + controllers
    ur_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ur_simulation_gz'),
            'launch', 'ur_sim_control.launch.py')),
        launch_arguments={
            'ur_type': 'ur5e',
            'world_file': world,
            'launch_rviz': 'false',      
        }.items(),
    )

    # MoveIt2 + RViz
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ur_moveit_config'),
            'launch', 'ur_moveit.launch.py')),
        launch_arguments={
            'ur_type': 'ur5e',
            'use_sim_time': 'true',
            'launch_rviz': 'true',
        }.items(),
    )

    return LaunchDescription([ur_sim, moveit])