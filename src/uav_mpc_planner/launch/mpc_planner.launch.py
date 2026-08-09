import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('uav_mpc_planner'), 'config')
    param_file = os.path.join(config_dir, 'mpc_params.yaml')

    mpc_cpp_node = Node(
        package='uav_mpc_planner',
        executable='mpc_controller_node',
        name='mpc_controller_node',
        output='screen',
        parameters=[param_file]
    )
    
    mpc_python_node = Node(
        package='uav_mpc_planner',
        executable='mpc_python_node.py',
        name='mpc_python_node',
        output='screen',
        parameters=[param_file]
    )

    return LaunchDescription([
        mpc_cpp_node,
        mpc_python_node
    ])
