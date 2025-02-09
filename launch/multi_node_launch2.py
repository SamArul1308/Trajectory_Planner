from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Path to ks_v2x_receiver launch file
    ks_v2x_receiver_launch_file = os.path.join(
        get_package_share_directory('ks_v2x_receiver'),
        'launch',
        'ks_v2x_receiver_launch.py'
    )


    # Nodes and included launch files
    obstacle_detector_node = Node(
        package='ks_obstacle_detection',
        executable='obstacle_detector',
        name='obstacle_detector',
        output='screen'
    )
    
    platoon_planner_node = Node(
        package='ks_platoon_planner',
        executable='platoon_planner',
        name='platoon_planner',
        output='screen'
    )
    
    
    traffic_light_responder_node = Node(
        package='ks_traffic_light_responder',
        executable='responder',
        name='responder',
        output='screen'
    )

    ydlidar_node = Node(
        package='ydlidar',
        executable='ydlidar_node',
        name='ydlidar_node',
        output='screen'
    )
    

    ks_v2x_receiver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(ks_v2x_receiver_launch_file)
    )

    ks_loc_node = Node(
        package='ks_loc',
        executable='ks_loc',
        name='ks_loc',
        output='screen'
    )

    trajectory_new_node = Node(
            package='ks_trajectory_planner',
            executable='trajectory_planner',  # updated executable name
            name='trajectory_planner',
            output='screen'
    )

    ackermann_to_pcan_node = Node(
        package='ros2pcan',
        executable='ackermann_to_pcan',
        name='ackermann_to_pcan',
        output='screen'
    )

    # Combine all nodes and launch files into a LaunchDescription
    return LaunchDescription([
        obstacle_detector_node,
        ydlidar_node,
        traffic_light_responder_node,
        ks_v2x_receiver_launch,
        ks_loc_node,
        trajectory_new_node,
        ackermann_to_pcan_node,
        platoon_planner_node,
    ])





