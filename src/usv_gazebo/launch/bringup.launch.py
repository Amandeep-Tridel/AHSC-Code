import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    
    use_sim_time = LaunchConfiguration('use_sim_time')
    
    ekf_params = PathJoinSubstitution([
        FindPackageShare('usv_navigation'), 'config', 'ekf_params.yaml'
    ])
    
    nav2_params = PathJoinSubstitution([
        FindPackageShare('usv_navigation'), 'params', 'nav2_params.yaml'
    ])
    
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('usv_gazebo'), 'launch', 'usv_gazebo.launch.py'])
        ]),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )
    
    sensor_sim_node = Node(
        package='usv_sensors',
        executable='sensor_sim_node',
        name='sensor_sim_node',
        parameters=[{'use_sim_time': use_sim_time, 'water_depth': 20.0}],
        output='screen'
    )
    
    robot_localization_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[ekf_params, {'use_sim_time': use_sim_time}],
        output='screen'
    )
    
    bathymetry_node = Node(
        package='usv_bathymetry',
        executable='bathymetry_node',
        name='bathymetry_node',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )
    
    moos_bridge_node = Node(
        package='moos_bridge',
        executable='moos_bridge_node',
        name='moos_bridge_node',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )
    
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch', 'bringup_launch.py'])
        ]),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params,
            'autostart': 'true'
        }.items()
    )
    
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        
        GroupAction([
            gazebo_launch,
            sensor_sim_node,
            robot_localization_node,
            bathymetry_node,
            moos_bridge_node,
            nav2_bringup
        ])
    ])
