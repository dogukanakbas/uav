import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('uav_mpc_planner'), 'config')
    param_file = os.path.join(config_dir, 'mpc_params.yaml')
    rviz_config_dir = os.path.join(config_dir, 'uav_mpc.rviz')

    # NMPC Control Node
    mpc_cpp_node = Node(
        package='uav_mpc_planner',
        executable='mpc_controller_node',
        name='mpc_controller_node',
        output='screen',
        parameters=[param_file]
    )
    
    # EKF + TensorRT Vision Node
    vision_ekf_node = Node(
        package='uav_mpc_planner',
        executable='vision_ekf_node.py',
        name='vision_ekf_node',
        output='screen',
        parameters=[param_file]
    )
    
    # Python Webcam AI Target Node (Replaces simulated target)
    webcam_yolo_node = Node(
        package='uav_mpc_planner',
        executable='webcam_yolo_node.py',
        name='webcam_yolo_node',
        output='screen',
        parameters=[param_file]
    )

    # RViz2 Node
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_dir],
        output='screen'
    )

    return LaunchDescription([
        mpc_cpp_node,
        vision_ekf_node,
        webcam_yolo_node,
        rviz_node
    ])
