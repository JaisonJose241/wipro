import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, AppendEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, EqualsSubstitution
from launch.actions import TimerAction


def generate_launch_description():
    bringup = get_package_share_directory('retail_bringup')
    world = os.path.join(bringup, 'worlds', 'retail_world.sdf')
    bridge_cfg = os.path.join(bringup, 'config', 'camera_bridge.yaml')

    # lets Gazebo resolve model://retail_bringup/meshes/d435.stl (D435 mesh with normals;
    # the upstream d435.dae has no normals and renders white in Gazebo)
    gz_resources = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(bringup))


    robot_xacro = os.path.join(bringup, 'urdf', 'ur5e_suction.urdf.xacro')
    # Gazebo + UR5e + controllers, with our world
    ur_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ur_simulation_gz'), 'launch', 'ur_sim_control.launch.py')),
        launch_arguments={
            'ur_type': 'ur5e',
            'world_file': world,
            'launch_rviz': 'false',
            'description_file': robot_xacro,
        }.items(),
    )

    # MoveIt2 + RViz
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ur_moveit_config'), 'launch', 'ur_moveit.launch.py')),
        launch_arguments={
            'ur_type': 'ur5e',
            'use_sim_time': 'true',
            'launch_rviz': 'true',
            'launch_servo': LaunchConfiguration('servo'),
        }.items(),
    )

    # shelf, table, tote, floor, camera pole -> MoveIt planning scene
    scene = Node(package='retail_scene', executable='scene_publisher', output='screen',
                 parameters=[{'use_sim_time': True}])

    # Gazebo camera topics -> ROS 2
    camera_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        name='camera_bridge', output='screen',
        parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
    )
# <pose>-0.3 -0.30 0 0 0 0</pose>
#  <pose>0 0 0.65 0 0.14 0.30</pose>
    # base_link -> camera_link (same pose as the camera in the world file)
    cam_tf = Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--x', '-0.3', '--y', '0.77', '--z', '0.65',
                   '--yaw', '-0.74', '--pitch', '0.14', '--roll', '0',
                   '--frame-id', 'base_link', '--child-frame-id', 'camera_link'],
        parameters=[{'use_sim_time': True}],
    )

    # camera_link (x forward) -> camera_optical_frame (z forward, x right, y down)
    optical_tf = Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--x', '0', '--y', '0', '--z', '0',
                   '--yaw', '-1.5708', '--pitch', '0', '--roll', '-1.5708',
                   '--frame-id', 'camera_link', '--child-frame-id', 'camera_optical_frame'],
        parameters=[{'use_sim_time': True}],
    )


    perception_arg = DeclareLaunchArgument(
    'perception', default_value='yolo',
    description='Which detector provides /detect_items: stub | color | yolo')

    servo_arg = DeclareLaunchArgument('servo', default_value='false',
                                description='Launch MoveIt Servo')

    stub_params = os.path.join(
        get_package_share_directory('retail_perception'), 'config', 'perception_stub.yaml')

    perception_stub = Node(
        package='retail_perception', executable='perception_stub',
        name='perception_stub', output='screen',
        parameters=[stub_params, {'use_sim_time': True}],
        condition=IfCondition(EqualsSubstitution(LaunchConfiguration('perception'), 'stub')),
    )

    # load forward_position_controller (inactive) so go_to_pose_servo can switch to it
    servo_controller_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['forward_position_controller', '-c', '/controller_manager',
                   '--inactive', '--controller-manager-timeout', '60'],
        condition=IfCondition(LaunchConfiguration('servo')),
    )

    orchestrator_params = os.path.join(
        get_package_share_directory('retail_orchestrator'), 'config', 'orchestrator.yaml')

    orchestrator = Node(
        package='retail_orchestrator', executable='orchestrator',
        name='orchestrator', output='screen',
        parameters=[orchestrator_params, {'use_sim_time': True}],
    )

    motion_server = Node(
        package='retail_orchestrator', executable='motion_server',
        name='motion_server', output='screen',
        parameters=[os.path.join(get_package_share_directory('retail_orchestrator'),
                                 'config', 'motion_server.yaml'),
                    {'use_sim_time': True}],
    )

    # start motion_server and the orchestrator a little later, once Gazebo and MoveIt are up
    orchestrator_delayed = TimerAction(period=15.0, actions=[motion_server, orchestrator])

    gripper_bridge = Node(
    package='ros_gz_bridge', executable='parameter_bridge',
    name='gripper_bridge', output='screen',
    parameters=[{'config_file': os.path.join(bringup, 'config', 'gripper_bridge.yaml'),
                    'use_sim_time': True}],
    )

    yolo_detector = Node(
        package='retail_perception', executable='yolo_detector',
        name='yolo_detector', output='screen',
        parameters=[{'use_sim_time': True, 'conf_threshold': 0.4}],
        condition=IfCondition(EqualsSubstitution(LaunchConfiguration('perception'), 'yolo')),
    )

    order_parser = Node(
        package='retail_orchestrator', executable='order_parser',
        name='order_parser', output='screen',
        parameters=[os.path.join(get_package_share_directory('retail_orchestrator'),
                                 'config', 'order_parser.yaml'),
                    {'use_sim_time': True}],
    )

    return LaunchDescription([gz_resources, perception_arg, servo_arg, ur_sim, moveit, scene,
                              camera_bridge, perception_stub, 
                              order_parser,
                              yolo_detector, gripper_bridge, servo_controller_spawner,
                              orchestrator_delayed])