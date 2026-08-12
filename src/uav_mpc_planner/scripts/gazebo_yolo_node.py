#!/usr/bin/env python3
"""
YOLO target-tracking node for a single Gazebo (Classic) simulation instance.
Subscribes to the Gazebo-bridged camera topic directly (no namespace) and
shows a local debug window. Detection/tracking logic lives in
yolo_target_tracker.py; for the namespaced/headless swarm variant see
webcam_yolo_node.py.
"""
import rclpy
from yolo_target_tracker import YoloTargetTrackerNode


def main(args=None):
    rclpy.init(args=args)
    node = YoloTargetTrackerNode(
        node_name='gazebo_yolo_node',
        image_topic='/camera/image_raw',
        show_window=True,
        window_title='Gazebo YOLO Camera',
    )

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
