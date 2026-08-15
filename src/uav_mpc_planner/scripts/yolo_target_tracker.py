"""
Shared YOLOv8 target-detection + EMA-smoothed pseudo-3D pose estimation logic.

This used to be duplicated almost verbatim between gazebo_yolo_node.py
(single Gazebo Classic sim, absolute /camera/image_raw topic, local debug
window) and webcam_yolo_node.py (per-drone swarm namespace, relative
camera_raw topic, headless). Both are now thin wrappers around
YoloTargetTrackerNode below, parameterized by node name / image topic /
whether to show a debug window, so the detection logic only has to be
maintained in one place.
"""
import os

import cv2
import rclpy
from rclpy.node import Node

try:
    from ultralytics import YOLO
    YOLO_AVAILABLE = True
except ImportError:
    YOLO_AVAILABLE = False

try:
    from ament_index_python.packages import get_package_share_directory
    MODEL_PATH = os.path.join(get_package_share_directory('uav_mpc_planner'), 'models', 'yolov8n.pt')
except Exception:
    # Fallback if running outside an installed ROS 2 workspace
    MODEL_PATH = os.path.join(os.path.dirname(__file__), '..', 'models', 'yolov8n.pt')

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from sensor_msgs.msg import CompressedImage, Image
from cv_bridge import CvBridge

# COCO class ids treated as a valid target: person, cell phone. Default/fallback when no
# DETECT_OBJECT instruction has configured anything else -- see
# _TARGET_CLASS_NAME_TO_COCO_ID and detect_target_class_callback below.
TARGET_CLASS_IDS = (0, 67)

# Name -> COCO class id, used by detect_target_class_callback() to turn a DETECT_OBJECT
# instruction's target_class string (see mission_planner/executor.py) into YOLO class ids.
# Deliberately small and extensible ("ilerleyen zamanlarda şekillenir" -- more classes get
# added here as they're needed, not baked into the plan schema). NOTE: "drone" is not a
# standard YOLOv8n/COCO class -- there is no entry for it yet; requesting it logs a clear
# warning and leaves detection unchanged rather than silently detecting nothing.
_TARGET_CLASS_NAME_TO_COCO_ID = {
    "person": 0,
    "cell phone": 67,
}


class YoloTargetTrackerNode(Node):
    """
    Detects a target (person/cell phone) with YOLOv8, converts its bounding
    box into an EMA-smoothed pseudo-3D pose (a screen-position/size
    heuristic, not true depth), and republishes it on
    'uav/target_estimated_pose' for the MPC nodes to track. Also implements
    the SCAN -> KAMIKAZE auto-escalation behavior and republishes an
    annotated video frame on 'uav/camera/image_compressed' for the GCS.

    :param node_name: ROS 2 node name (also used for logging).
    :param image_topic: Camera image topic to subscribe to. Pass an
        absolute topic (leading '/') to bypass any namespace, or a relative
        topic to respect one (e.g. per-drone swarm namespacing).
    :param show_window: If True, also display the annotated frame in a
        local OpenCV window (only meaningful when a display is attached).
    :param window_title: Title for the OpenCV window when show_window=True.
    """

    def __init__(self, node_name, image_topic, show_window=False, window_title=None):
        super().__init__(node_name)

        self.show_window = show_window
        self.window_title = window_title or node_name

        self.publisher_ = self.create_publisher(PoseStamped, 'uav/target_estimated_pose', 10)
        self.image_pub_ = self.create_publisher(CompressedImage, 'uav/camera/image_compressed', 10)
        self.mode_pub_ = self.create_publisher(String, 'uav/mission_mode', 10)
        self.mode_sub_ = self.create_subscription(String, 'uav/mission_mode', self.mode_callback, 10)
        self.image_sub_ = self.create_subscription(Image, image_topic, self.image_callback, 10)
        # DETECT_OBJECT instruction's target_class, forwarded here by
        # mission_planner's ros_bridge.py/ros_bridge_px4_native.py -- see
        # detect_target_class_callback below. Entirely optional: if nothing is ever
        # published here, detection keeps using the TARGET_CLASS_IDS default.
        self.detect_target_class_sub_ = self.create_subscription(
            String, 'uav/detect_target_class', self.detect_target_class_callback, 10)

        self.cv_bridge = CvBridge()

        # Extract drone ID from namespace (e.g. '/px4_1' -> 1) for future
        # multi-drone GCS routing; harmless/unused on a single-drone setup.
        ns = self.get_namespace()
        try:
            self.drone_id = int(ns.split('_')[-1])
        except ValueError:
            self.drone_id = 1
            self.get_logger().warn(f"Could not parse drone ID from namespace {ns}, defaulting to 1")

        self.get_logger().info(f"Initializing {node_name}...")

        # EMA Filter Variables
        self.ema_x = 5.0
        self.ema_y = 0.0
        self.ema_z = 7.0
        self.alpha = 0.1

        self.mission_mode = "TRACK"  # Default mode
        self.target_class_ids = TARGET_CLASS_IDS  # overridden by detect_target_class_callback

        if not YOLO_AVAILABLE:
            self.get_logger().error("ultralytics package not found! Please run: pip install ultralytics")
            self.model = None
        else:
            self.model = YOLO(MODEL_PATH)

        self.get_logger().info(f"{node_name} started. Waiting for camera images on '{image_topic}'...")

    def mode_callback(self, msg):
        new_mode = msg.data.upper()
        if new_mode in ["TRACK", "KAMIKAZE", "SCAN", "GOTO"]:
            if self.mission_mode != new_mode:
                self.get_logger().info(f"MISSION MODE CHANGED TO: {new_mode}")
                self.mission_mode = new_mode

    def detect_target_class_callback(self, msg):
        name = msg.data.strip().lower()
        coco_id = _TARGET_CLASS_NAME_TO_COCO_ID.get(name)
        if coco_id is None:
            self.get_logger().warn(
                f"DETECT_OBJECT requested target_class={name!r}, which has no known COCO "
                f"class mapping (known: {sorted(_TARGET_CLASS_NAME_TO_COCO_ID)}) -- leaving "
                "detection classes unchanged."
            )
            return
        self.get_logger().info(f"Detection target class set to {name!r} (COCO id {coco_id}).")
        self.target_class_ids = (coco_id,)

    def image_callback(self, msg):
        if self.model is None:
            return

        try:
            frame = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"Failed to convert image: {e}")
            return

        results = self.model(frame, verbose=False)

        target_found = False
        target_bbox = None

        for r in results:
            for box in r.boxes:
                cls_id = int(box.cls[0])
                if cls_id in self.target_class_ids:
                    target_bbox = box.xyxy[0].cpu().numpy()
                    target_found = True

                    color = (0, 0, 255) if self.mission_mode == "KAMIKAZE" else (0, 255, 0)
                    cv2.rectangle(frame, (int(target_bbox[0]), int(target_bbox[1])),
                                  (int(target_bbox[2]), int(target_bbox[3])), color, 2)
                    cv2.putText(frame, f"TARGET [{self.mission_mode}]", (int(target_bbox[0]), int(target_bbox[1] - 10)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.9, color, 2)
                    break
            if target_found:
                break

        H, W, _ = frame.shape

        if target_found:
            x1, y1, x2, y2 = target_bbox
            cx = (x1 + x2) / 2.0
            cy = (y1 + y2) / 2.0
            box_area = (x2 - x1) * (y2 - y1)

            if self.mission_mode == "KAMIKAZE":
                # Push the target far into the depth (simulating a strike/ramming maneuver)
                target_x = 50.0
            else:
                # Tracking mode: Maintain 15% screen size distance
                ref_area = (W * H) * 0.15
                target_x = 5.0 + (ref_area - box_area) * 0.00005

            target_y = (W / 2.0 - cx) * 0.02
            target_z = 7.0 + (H / 2.0 - cy) * 0.02

            # Apply EMA Filter
            self.ema_x = self.alpha * target_x + (1 - self.alpha) * self.ema_x
            self.ema_y = self.alpha * target_y + (1 - self.alpha) * self.ema_y
            self.ema_z = self.alpha * target_z + (1 - self.alpha) * self.ema_z

            # INTERRUPT SCAN MODE: If we are scanning and find a target, automatically attack!
            if self.mission_mode == "SCAN":
                self.get_logger().info("TARGET DETECTED DURING SCAN! ENGAGING KAMIKAZE!")
                attack_msg = String()
                attack_msg.data = "KAMIKAZE"
                self.mode_pub_.publish(attack_msg)
                self.mission_mode = "KAMIKAZE"

        # ALWAYS PUBLISH THE LAST KNOWN TARGET POSE
        msg_pose = PoseStamped()
        msg_pose.header.stamp = self.get_clock().now().to_msg()
        msg_pose.header.frame_id = "map"

        msg_pose.pose.position.x = float(self.ema_x)
        msg_pose.pose.position.y = float(self.ema_y)
        msg_pose.pose.position.z = float(self.ema_z)

        self.publisher_.publish(msg_pose)

        if target_found:
            color = (0, 0, 255) if self.mission_mode == "KAMIKAZE" else (255, 0, 0)
            cv2.putText(frame, f"X:{self.ema_x:.1f} Y:{self.ema_y:.1f} Z:{self.ema_z:.1f}",
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, color, 2)

        # Publish compressed image for the Web GCS
        try:
            img_msg = self.cv_bridge.cv2_to_compressed_imgmsg(frame, dst_format='jpeg')
            self.image_pub_.publish(img_msg)
        except Exception as e:
            self.get_logger().error(f"Failed to publish image: {e}")

        if self.show_window:
            cv2.imshow(self.window_title, frame)
            cv2.waitKey(1)

    def destroy_node(self):
        if self.show_window:
            cv2.destroyAllWindows()
        super().destroy_node()
