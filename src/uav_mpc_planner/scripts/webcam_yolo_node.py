#!/usr/bin/env python3
"""
YOLO target-tracking node for a namespaced swarm drone (headless, no debug
window). Subscribes to the per-drone bridged camera topic. Detection/
tracking logic lives in yolo_target_tracker.py; for the single-sim variant
with a local debug window see gazebo_yolo_node.py.
"""
import rclpy
from yolo_target_tracker import YoloTargetTrackerNode


def main(args=None):
    rclpy.init(args=args)
    node = YoloTargetTrackerNode(
        node_name='webcam_yolo_node',
        image_topic='camera_raw',
        show_window=False,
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
