import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('uav_mpc_planner')
    
    return LaunchDescription([
        # MPC Controller Node
        Node(
            package='uav_mpc_planner',
            executable='mpc_controller_node',
            name='mpc_controller_node',
            output='screen',
            parameters=[os.path.join(pkg_share, 'config', 'mpc_params.yaml')]
        ),
        # EKF Template
        Node(
            package='uav_mpc_planner',
            executable='vision_ekf_node.py',
            name='vision_ekf_node',
            output='screen'
        ),
        # Webcam YOLO Tracker
        Node(
            package='uav_mpc_planner',
            executable='webcam_yolo_node.py',
            name='webcam_yolo_node',
            output='screen'
        ),
        # GCS Web Server & AI Chat
        Node(
            package='uav_mpc_planner',
            executable='gcs_server_node.py',
            name='gcs_server_node',
            output='screen'
        ),
        # RViz2 is removed here because the Web GCS replaces its need, 
        # but we could optionally keep it. We'll disable it for a cleaner launch.
    ])
