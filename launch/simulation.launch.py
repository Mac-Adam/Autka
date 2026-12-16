import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.actions import ExecuteProcess


def generate_launch_description():
    pkg_dir = get_package_share_directory('roboracer_sim')
    description_dir = get_package_share_directory('roboracer_description')

    world_file = os.path.join(pkg_dir, 'worlds', 'track.sdf')
    bridge_config = os.path.join(pkg_dir, 'config', 'bridge_config.yaml')
    xacro_file = os.path.join(pkg_dir, 'urdf', 'roboracer.urdf.xacro')
    rviz_config = os.path.join(pkg_dir, 'config', 'my_rviz.rviz')
    
    body_arg = DeclareLaunchArgument('body', default_value='shell', choices=['shell', 'open'])
    rviz_arg = DeclareLaunchArgument('rviz', default_value='true')
    slam_arg = DeclareLaunchArgument('slam', default_value='true')
    planner_control_arg = DeclareLaunchArgument(
        'planner_control', default_value='false',
        description='Drive using the occupancy-grid planner')
    rviz_fixed_frame_arg = DeclareLaunchArgument(
        'rviz_fixed_frame', default_value='map')
    
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' body:=', LaunchConfiguration('body')]),
        value_type=str
    )
    
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen'
    )
    
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': '-r ' + world_file}.items()
    )
    
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'roboracer',
                   '-x', '-0.575', '-y', '-2.36', '-z', '0.05', '-Y', '3.1416'],
        output='screen'
    )
    
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config}],
        output='screen'
    )
    
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=[
            '-d', rviz_config,
            '-f', LaunchConfiguration('rviz_fixed_frame'),
        ],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen'
    )

    cartographer = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        arguments=[
            '-configuration_directory', os.path.join(pkg_dir, 'config'),
            '-configuration_basename', 'cartographer_2d.lua',
        ],
        remappings=[('scan', '/scan'), ('odom', '/odom')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('slam')),
        output='screen',
    )

    occupancy_grid = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        arguments=['-resolution', '0.05', '-publish_period_sec', '1.0'],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('slam')),
        output='screen',
    )
    
    lidar_controller = ExecuteProcess(
        cmd=[
            'python3',
            os.path.join(pkg_dir, 'nodes', 'lidar_controller.py'),
        ],
        output='screen',
    )

    
    pursuit_command = [
        'python3', os.path.join(pkg_dir, 'nodes', 'pure_pursuit.py'),
        '--ros-args', '-p', 'use_sim_time:=true',
    ]
    pure_pursuit = ExecuteProcess(
        cmd=pursuit_command,
        condition=UnlessCondition(LaunchConfiguration('planner_control')),
        output='screen',
    )
    planner_pursuit = ExecuteProcess(
        cmd=pursuit_command + ['-r', '/local_path:=/planner_follow_path'],
        condition=IfCondition(LaunchConfiguration('planner_control')),
        output='screen',
    )

    path_planner = Node(
        package='roboracer_sim',
        executable='path_planner',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        body_arg,
        rviz_arg,
        slam_arg,
        planner_control_arg,
        rviz_fixed_frame_arg,
        robot_state_publisher,
        gazebo,
        spawn_robot,
        bridge,
        rviz,
        cartographer,
        occupancy_grid,
        lidar_controller,
        pure_pursuit,
        planner_pursuit,
        path_planner,
    ])
