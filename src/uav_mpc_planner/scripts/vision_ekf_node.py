#!/usr/bin/env python3
"""
Vision + EKF target-tracking node for the TensorRT/Jetson deployment path.

Unlike webcam_yolo_node.py / gazebo_yolo_node.py (which run the ultralytics YOLO
model directly and derive a pseudo-3D position from a hand-tuned bbox-size heuristic),
this node targets onboard Jetson hardware: it runs a compiled TensorRT engine
(TensorRTYOLOv8, pinhole-model 3D estimate from a known real-world target width) and
smooths/predicts the result through a constant-velocity EKF (EKFTracker), so the MPC
gets a filtered, temporally-consistent target position even across occasional missed
detections.

This node deliberately does NOT replicate the automatic SCAN -> KAMIKAZE mode
escalation found in the other two vision nodes: it only produces a target pose
estimate. Mission-mode transitions remain the responsibility of mission logic /
the operator, not the vision node.
"""
import os
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
import cv2

from ekf_tracker import EKFTracker

try:
    from tensorrt_yolov8 import TensorRTYOLOv8
    TENSORRT_AVAILABLE = True
    _IMPORT_ERROR = None
except ImportError as e:
    TENSORRT_AVAILABLE = False
    _IMPORT_ERROR = e

from sensor_msgs.msg import CompressedImage, Image
from cv_bridge import CvBridge


class VisionEKFNode(Node):
    def __init__(self):
        super().__init__('vision_ekf_node')

        # Parameters (see config/mpc_params.yaml -> vision_ekf_node.ros__parameters)
        self.declare_parameter('camera_topic', '/camera/image_raw')
        self.declare_parameter('engine_path', '/path/to/yolov8n.engine')
        self.declare_parameter('known_object_width', 0.5)
        self.declare_parameter('dt', 0.05)
        self.declare_parameter('camera_fx', 554.25)
        self.declare_parameter('camera_fy', 554.25)
        self.declare_parameter('camera_cx', 320.0)
        self.declare_parameter('camera_cy', 240.0)
        self.declare_parameter('detection_timeout_sec', 1.0)

        camera_topic = self.get_parameter('camera_topic').value
        engine_path = self.get_parameter('engine_path').value
        known_object_width = self.get_parameter('known_object_width').value
        dt = self.get_parameter('dt').value
        fx = self.get_parameter('camera_fx').value
        fy = self.get_parameter('camera_fy').value
        cx = self.get_parameter('camera_cx').value
        cy = self.get_parameter('camera_cy').value
        self.detection_timeout_sec = self.get_parameter('detection_timeout_sec').value

        self.cv_bridge = CvBridge()
        self.ekf = EKFTracker(dt=dt)
        self.last_detection_time = None

        self.publisher_ = self.create_publisher(PoseStamped, 'uav/target_estimated_pose', 10)
        self.image_pub_ = self.create_publisher(CompressedImage, 'uav/camera/image_compressed', 10)
        self.image_sub_ = self.create_subscription(Image, camera_topic, self.image_callback, 10)

        self.trt_yolo = None
        if not TENSORRT_AVAILABLE:
            self.get_logger().error(
                f"tensorrt/pycuda not importable ({_IMPORT_ERROR}); vision_ekf_node needs a Jetson/"
                "TensorRT environment. This node will idle without publishing detections."
            )
        elif not os.path.exists(engine_path):
            self.get_logger().error(
                f"TensorRT engine not found at '{engine_path}'. Export/build it for your target device "
                "(see tensorrt_yolov8.py) and set the 'engine_path' parameter. This node will idle."
            )
        else:
            K = [[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]]
            try:
                self.trt_yolo = TensorRTYOLOv8(engine_path, K_matrix=K, known_object_width=known_object_width)
                self.get_logger().info(f"Loaded TensorRT engine from '{engine_path}'.")
            except Exception as e:
                self.get_logger().error(f"Failed to initialize TensorRT engine: {e}")
                self.trt_yolo = None

        self.get_logger().info("Vision EKF Node started (TensorRT + EKF target tracking).")

    def image_callback(self, msg):
        if self.trt_yolo is None:
            return

        try:
            frame = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"Failed to convert image: {e}")
            return

        try:
            pos_3d, bbox = self.trt_yolo.infer(frame)
        except Exception as e:
            self.get_logger().error(f"TensorRT inference failed: {e}")
            return

        now = self.get_clock().now()

        if pos_3d is not None:
            # NOTE: predict() advances by self.ekf.dt, but this callback fires on frame
            # arrival, not a fixed timer -- dt is approximate. Good enough for a first
            # real integration; swap for a wall-clock-measured dt if jitter matters.
            self.ekf.predict()
            self.ekf.update(pos_3d)
            self.last_detection_time = now

            x1, y1, x2, y2 = [int(v) for v in bbox]
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(frame, "TARGET (TRT)", (x1, max(0, y1 - 10)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)
        else:
            # No detection this frame: coast the filter forward on its motion model only.
            self.ekf.predict()

        # Don't publish until we've had at least one real detection, and stop publishing
        # (rather than freewheel on a stale/drifted estimate) once detections go stale.
        if self.last_detection_time is not None:
            age_sec = (now - self.last_detection_time).nanoseconds / 1e9
            if age_sec <= self.detection_timeout_sec:
                est = self.ekf.x.ravel()  # [px, py, pz, vx, vy, vz]
                msg_pose = PoseStamped()
                msg_pose.header.stamp = now.to_msg()
                msg_pose.header.frame_id = "map"
                msg_pose.pose.position.x = float(est[0])
                msg_pose.pose.position.y = float(est[1])
                msg_pose.pose.position.z = float(est[2])
                self.publisher_.publish(msg_pose)

        self._publish_debug_image(frame)

    def _publish_debug_image(self, frame):
        try:
            img_msg = self.cv_bridge.cv2_to_compressed_imgmsg(frame, dst_format='jpeg')
            self.image_pub_.publish(img_msg)
        except Exception as e:
            self.get_logger().error(f"Failed to publish debug image: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = VisionEKFNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
