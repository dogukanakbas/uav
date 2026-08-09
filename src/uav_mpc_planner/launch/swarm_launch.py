from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, GroupAction
from launch_ros.actions import PushRosNamespace

def generate_launch_description():
    ld = LaunchDescription()

    # Number of drones in the swarm
    num_drones = 4

    for i in range(1, num_drones + 1):
        namespace = f'drone{i}'
        
        # Group action allows us to push a namespace to all nodes inside
        drone_group = GroupAction([
            PushRosNamespace(namespace),
            
            # GCS Server Node (Python)
            Node(
                package='uav_mpc_planner',
                executable='gcs_server_node.py',
                name='gcs_server_node',
                output='screen',
            ),
            
            # YOLO Vision Node (Python)
            Node(
                package='uav_mpc_planner',
                executable='webcam_yolo_node.py',
                name='webcam_yolo_node',
                output='screen',
            ),
            
            # MPC Controller Node (C++)
            Node(
                package='uav_mpc_planner',
                executable='mpc_controller_node',
                name='mpc_controller_node',
                output='screen',
            )
        ])
        
        ld.add_action(drone_group)

    return ld
