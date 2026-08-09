#!/usr/bin/env python3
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

from std_msgs.msg import String
from sensor_msgs.msg import CompressedImage
from cv_bridge import CvBridge

class WebcamYoloNode(Node):
    def __init__(self):
        super().__init__('webcam_yolo_node')
        self.publisher_ = self.create_publisher(PoseStamped, 'uav/target_estimated_pose', 10)
        self.image_pub_ = self.create_publisher(CompressedImage, 'uav/camera/image_compressed', 10)
        self.mode_pub_ = self.create_publisher(String, 'uav/mission_mode', 10)
        self.mode_sub_ = self.create_subscription(String, 'uav/mission_mode', self.mode_callback, 10)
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
            self.model = YOLO('yolov8n.pt')
            
        self.cap = cv2.VideoCapture(0)
        if not self.cap.isOpened():
            self.get_logger().error("Cannot open webcam!")
            
        self.get_logger().info("Webcam YOLO Node Started. Look at the camera!")

    def mode_callback(self, msg):
        new_mode = msg.data.upper()
        if new_mode in ["TRACK", "KAMIKAZE", "SCAN", "GOTO"]:
            if self.mission_mode != new_mode:
                self.get_logger().info(f"MISSION MODE CHANGED TO: {new_mode}")
                self.mission_mode = new_mode

    def process_frame(self):
        if self.model is None or not self.cap.isOpened():
            return
            
        ret, frame = self.cap.read()
        if not ret:
            return
            
        frame = cv2.flip(frame, 1)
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
                # It ignores the ref_area and just demands a huge X coordinate.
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
            
        # ALWAYS PUBLISH THE LAST KNOWN TARGET POSE (Otherwise MPC times out and PX4 crashes!)
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        
        msg.pose.position.x = float(self.ema_x)
        msg.pose.position.y = float(self.ema_y)
        msg.pose.position.z = float(self.ema_z)
        
        self.publisher_.publish(msg)
        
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

        # cv2.imshow("Webcam YOLO Tracker", frame)
        # cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = WebcamYoloNode()
    
    try:
        # Run the loop in the main thread for macOS GUI compatibility
        while rclpy.ok():
            node.process_frame()
            rclpy.spin_once(node, timeout_sec=0.01)
    except KeyboardInterrupt:
        pass
    finally:
        if node.cap.isOpened():
            node.cap.release()
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
