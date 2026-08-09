#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped

class MpcPythonNode(Node):
    def __init__(self):
        super().__init__('mpc_python_node')
        
        self.declare_parameter('model_path', 'models/dummy_model.onnx')
        model_path = self.get_parameter('model_path').get_parameter_value().string_value
        
        self.publisher_ = self.create_publisher(PoseStamped, 'python_setpoint', 10)
        timer_period = 0.1  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.get_logger().info(f'MPC Python Node initialized. Model path: {model_path}')

    def timer_callback(self):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.position.x = 1.0
        msg.pose.position.y = 0.0
        msg.pose.position.z = 2.0
        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = MpcPythonNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
