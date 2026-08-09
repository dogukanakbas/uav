#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
import math
import time

class SimulatedTargetNode(Node):
    def __init__(self):
        super().__init__('simulated_target_node')
        # Publish directly to the topic the MPC node listens to
        self.publisher_ = self.create_publisher(PoseStamped, '/uav/target_estimated_pose', 10)
        
        # 20 Hz generation rate
        self.timer = self.create_timer(0.05, self.timer_callback)
        self.start_time = time.time()
        
        self.get_logger().info('Simulated Target Node started. Simulating dynamic target (Circle + Sine Z).')

    def timer_callback(self):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        
        t = time.time() - self.start_time
        
        # Movement Parameters
        radius = 5.0
        angular_speed = 0.5 # rad/s
        
        # Kinematics: X, Y in circle, Z in sinusoidal motion
        msg.pose.position.x = radius * math.cos(angular_speed * t)
        msg.pose.position.y = radius * math.sin(angular_speed * t)
        msg.pose.position.z = 5.0 + 2.0 * math.sin(0.2 * t)
        
        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = SimulatedTargetNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
