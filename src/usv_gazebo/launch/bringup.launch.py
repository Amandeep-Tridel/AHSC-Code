import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    
    use_sim_time = LaunchConfiguration('use_sim_time')
    
    ekf_params = PathJoinSubstitution([
        FindPackageShare('usv_navigation'), 'config', 'ekf_params.yaml'
    ])
    
    nav2_params = PathJoinSubstitution([
        FindPackageShare('usv_navigation'), 'params', 'nav2_params.yaml'
    ])
    
    rviz_config = PathJoinSubstitution([
        FindPackageShare('usv_description'), 'config', 'usv.rviz'
    ])
    
    nodes = [
        Node(
            package='usv_sensors',
            executable='sensor_sim_node',
            name='sensor_sim_node',
            parameters=[{'use_sim_time': use_sim_time, 'water_depth': 20.0}],
            output='screen'
        ),
        
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            parameters=[ekf_params, {'use_sim_time': use_sim_time}],
            output='screen'
        ),
        
        Node(
            package='usv_bathymetry',
            executable='bathymetry_node',
            name='bathymetry_node',
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen'
        ),
        
        Node(
            package='moos_bridge',
            executable='moos_bridge_node',
            name='moos_bridge_node',
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen'
        ),
        
        Node(
            package='usv_control',
            executable='thruster_controller',
            name='thruster_controller',
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen'
        ),
        
        Node(
            package='usv_control',
            executable='survey_controller',
            name='survey_controller',
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen'
        ),
        
        Node(
            package='usv_obstacle',
            executable='obstacle_avoidance_node',
            name='obstacle_avoidance',
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen'
        ),
        
        Node(
            package='usv_safety',
            executable='safety_monitor',
            name='safety_monitor',
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen'
        ),
        
        Node(
            package='usv_safety',
            executable='power_management',
            name='power_management',
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen'
        ),
        
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen'
        ),
    ]
    
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        GroupAction(nodes)
    ])
