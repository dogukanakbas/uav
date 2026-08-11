#!/usr/bin/env python3
import os
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
import cv2
import numpy as np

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

from std_msgs.msg import String
from sensor_msgs.msg import CompressedImage, Image
from cv_bridge import CvBridge

class WebcamYoloNode(Node):
    def __init__(self):
        super().__init__('webcam_yolo_node')
        self.publisher_ = self.create_publisher(PoseStamped, 'uav/target_estimated_pose', 10)
        self.image_pub_ = self.create_publisher(CompressedImage, 'uav/camera/image_compressed', 10)
        self.mode_pub_ = self.create_publisher(String, 'uav/mission_mode', 10)
        self.mode_sub_ = self.create_subscription(String, 'uav/mission_mode', self.mode_callback, 10)
        
        # Extract drone ID from namespace (e.g. '/px4_1' -> 1)
        ns = self.get_namespace()
        try:
            drone_id = int(ns.split('_')[-1])
        except ValueError:
            drone_id = 1
            self.get_logger().warn(f"Could not parse drone ID from namespace {ns}, defaulting to 1")

        # Subscribe to bridged camera image from Gazebo
        self.image_sub_ = self.create_subscription(Image, 'camera_raw', self.image_callback, 10)

        self.cv_bridge = CvBridge()
        
        self.get_logger().info("Initializing Webcam YOLO Node...")
        
        # EMA Filter Variables
        self.ema_x = 5.0
        self.ema_y = 0.0
        self.ema_z = 7.0
        self.alpha = 0.1
        
        self.mission_mode = "TRACK" # Default mode
        
        if not YOLO_AVAILABLE:
            self.get_logger().error("ultralytics package not found! Please run: pip install ultralytics")
            self.model = None
        else:
            self.model = YOLO(MODEL_PATH)
            
        self.get_logger().info("Webcam YOLO Node Started. Waiting for images...")

    def mode_callback(self, msg):
        new_mode = msg.data.upper()
        if new_mode in ["TRACK", "KAMIKAZE", "SCAN", "GOTO"]:
            if self.mission_mode != new_mode:
                self.get_logger().info(f"MISSION MODE CHANGED TO: {new_mode}")
                self.mission_mode = new_mode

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
            boxes = r.boxes
            for box in boxes:
                cls_id = int(box.cls[0])
                if cls_id == 0 or cls_id == 67: # person or cell phone
                    target_bbox = box.xyxy[0].cpu().numpy()
                    target_found = True
                    
                    color = (0, 0, 255) if self.mission_mode == "KAMIKAZE" else (0, 255, 0)
                    cv2.rectangle(frame, (int(target_bbox[0]), int(target_bbox[1])), 
                                  (int(target_bbox[2]), int(target_bbox[3])), color, 2)
                    cv2.putText(frame, f"TARGET [{self.mission_mode}]", (int(target_bbox[0]), int(target_bbox[1]-10)), 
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
                
            target_y = (W/2.0 - cx) * 0.02 
            target_z = 7.0 + (H/2.0 - cy) * 0.02 
            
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

        # Publish compressed image for Web UI
        try:
            img_msg = self.cv_bridge.cv2_to_compressed_imgmsg(frame, dst_format='jpeg')
            self.image_pub_.publish(img_msg)
        except Exception as e:
            self.get_logger().error(f"Failed to publish image: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = WebcamYoloNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
