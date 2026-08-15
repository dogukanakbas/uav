from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, GroupAction, ExecuteProcess
from launch_ros.actions import PushRosNamespace

def generate_launch_description():
    ld = LaunchDescription()

    # Start MicroXRCEAgent for PX4 ROS 2 Bridge
    xrce_agent = ExecuteProcess(
        cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'],
        output='screen'
    )
    ld.add_action(xrce_agent)

    # GCS Server Node (Python) - Runs once globally for the whole swarm.
    # UAV_STACK=px4_native tells it to command mpc_python_node.py (via
    # mission_planner/ros_bridge_px4_native.py) instead of MAVROS -- uav_mpc_launch.py
    # sets neither of these, so the single-drone MAVROS stack is unaffected.
    # UAV_TARGET_NS picks which drone in the swarm receives chat/map commands; only one
    # for now, see ROADMAP.md for multi-drone assignment.
    gcs_node = Node(
        package='uav_mpc_planner',
        executable='gcs_server_node.py',
        name='gcs_server_node',
        output='screen',
        additional_env={'UAV_STACK': 'px4_native', 'UAV_TARGET_NS': 'px4_1'},
    )
    ld.add_action(gcs_node)

    # Number of drones in the swarm
    num_drones = 4

    for i in range(1, num_drones + 1):
        namespace = f'px4_{i}' # match PX4 namespace
        
        gz_topic = f'/world/default/model/x500_depth_{i}/link/camera_link/sensor/IMX214/image'
        
        # Bridge the Gazebo image topic to ROS 2
        bridge_node = Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='image_bridge',
            arguments=[f'{gz_topic}@sensor_msgs/msg/Image[gz.msgs.Image'],
            output='screen',
            remappings=[
                (gz_topic, 'camera_raw')
            ]
        )
        
        # Group action allows us to push a namespace to all nodes inside
        drone_group = GroupAction([
            PushRosNamespace(namespace),
            
            bridge_node,
            
            # YOLO Vision Node (Python)
            Node(
                package='uav_mpc_planner',
                executable='webcam_yolo_node.py',
                name='webcam_yolo_node',
                output='screen',
            ),
            
            # MPC Controller Node (Python)
            Node(
                package='uav_mpc_planner',
                executable='mpc_python_node.py',
                name='mpc_python_node',
                output='screen',
            )
        ])
        
        ld.add_action(drone_group)

    return ld
