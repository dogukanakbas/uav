#!/usr/bin/env python3
import os
import rclpy
from rclpy.node import Node
import asyncio
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles
import uvicorn
import threading
import json
import base64

from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from sensor_msgs.msg import CompressedImage

class GCSServerNode(Node):
    def __init__(self):
        super().__init__('gcs_server_node')
        
        # ROS 2 Subscriptions
        self.create_subscription(PoseStamped, 'mavros/local_position/pose', self.pose_cb, 10)
        self.create_subscription(State, 'mavros/state', self.state_cb, 10)
        self.create_subscription(CompressedImage, 'uav/camera/image_compressed', self.image_cb, 10)
        
        # ROS 2 Publishers
        self.mode_pub = self.create_publisher(String, 'uav/mission_mode', 10)
        self.waypoint_pub = self.create_publisher(PoseStamped, 'uav/gcs_waypoint', 10)
        
        # ROS 2 Services
        self.arming_cli = self.create_client(CommandBool, 'mavros/cmd/arming')
        self.takeoff_cli = self.create_client(CommandTOL, 'mavros/cmd/takeoff')
        self.setmode_cli = self.create_client(SetMode, 'mavros/set_mode')
        
        # Telemetry Data
        self.telemetry = {
            "altitude": 0.0,
            "x": 0.0,
            "y": 0.0,
            "mode": "UNKNOWN",
            "armed": False,
            "mission": "TRACK"
        }
        
        # Video Frame (latest)
        self.latest_frame = None
        
        self.get_logger().info("GCS ROS2 Node Initialized.")

    def pose_cb(self, msg):
        self.telemetry["altitude"] = msg.pose.position.z
        self.telemetry["x"] = msg.pose.position.x
        self.telemetry["y"] = msg.pose.position.y

    def state_cb(self, msg):
        self.telemetry["mode"] = msg.mode
        self.telemetry["armed"] = msg.armed

    def image_cb(self, msg):
        self.latest_frame = msg.data

    def handle_chat_command(self, text):
        import re
        text = text.lower()
        response = "Komut anlaşılamadı. Lütfen 'kalkış', 'kamikaze', 'takip', 'tara' veya '10 metre ileri' gibi kelimeler kullanın."
        
        # Parse GOTO / Position Commands
        match_fwd = re.search(r'(\d+)\s*metre\s*(ileri)', text)
        match_bwd = re.search(r'(\d+)\s*metre\s*(geri)', text)
        match_right = re.search(r'(\d+)\s*metre\s*(sağa|sağ)', text)
        match_left = re.search(r'(\d+)\s*metre\s*(sola|sol)', text)
        match_up = re.search(r'(\d+)\s*metre\s*(yüksel|yukarı)', text)
        match_down = re.search(r'(\d+)\s*metre\s*(alçal|aşağı)', text)

        dx, dy, dz = 0.0, 0.0, 0.0
        if match_fwd: dx = float(match_fwd.group(1))
        if match_bwd: dx = -float(match_bwd.group(1))
        if match_left: dy = float(match_left.group(1))
        if match_right: dy = -float(match_right.group(1))
        if match_up: dz = float(match_up.group(1))
        if match_down: dz = -float(match_down.group(1))

        if dx != 0 or dy != 0 or dz != 0:
            mode_msg = String()
            mode_msg.data = "GOTO"
            self.mode_pub.publish(mode_msg)
            self.telemetry["mission"] = "GOTO"
            self.send_setmode("OFFBOARD")
            
            wp = PoseStamped()
            wp.header.stamp = self.get_clock().now().to_msg()
            wp.header.frame_id = "map"
            wp.pose.position.x = self.telemetry["x"] + dx
            wp.pose.position.y = self.telemetry["y"] + dy
            wp.pose.position.z = self.telemetry["altitude"] + dz
            self.waypoint_pub.publish(wp)
            return f"GOTO KABUL EDİLDİ: Uçak istenilen koordinata (X:+{dx}m, Y:+{dy}m, Z:+{dz}m) otonom uçuş gerçekleştiriyor."
            
        elif "tara" in text or "devriye" in text:
            msg = String()
            msg.data = "SCAN"
            self.mode_pub.publish(msg)
            self.telemetry["mission"] = "SCAN"
            self.send_setmode("OFFBOARD")
            response = "TARAMA GÖREVİ ONAYLANDI! Otopilot zikzak (devriye) rotası oluşturuyor."

        elif "kalkış" in text or "takeoff" in text or "kalk" in text:
            self.send_arm(True)
            self.send_takeoff(493.0)
            self.send_setmode("OFFBOARD")
            response = "Anlaşıldı komutanım. Uçak motorları çalıştırıldı, 5 metre irtifaya kalkış yapılıyor ve kontrol Otopilot'a (Yapay Zeka) devrediliyor!"
            
        elif "kamikaze" in text or "saldır" in text:
            msg = String()
            msg.data = "KAMIKAZE"
            self.mode_pub.publish(msg)
            self.telemetry["mission"] = "KAMIKAZE"
            self.send_setmode("OFFBOARD")
            response = "KAMIKAZE GÖREVİ ONAYLANDI! Güvenli mesafe iptal edildi, Otopilot (OFFBOARD) aktif!"
            
        elif "takip" in text or "koru" in text:
            msg = String()
            msg.data = "TRACK"
            self.mode_pub.publish(msg)
            self.telemetry["mission"] = "TRACK"
            self.send_setmode("OFFBOARD")
            response = "Takip modu aktif. Otopilot (OFFBOARD) devrede."
            
        elif "in" in text or "land" in text:
            self.send_setmode("AUTO.LAND")
            response = "Uçağa iniş (Land) komutu verildi. Üsse dönülüyor."
            
        return response

    # Service helpers
    def send_arm(self, value):
        req = CommandBool.Request()
        req.value = value
        self.arming_cli.call_async(req)

    def send_takeoff(self, alt):
        req = CommandTOL.Request()
        req.altitude = float(alt)
        self.takeoff_cli.call_async(req)

    def send_setmode(self, custom_mode):
        req = SetMode.Request()
        req.custom_mode = custom_mode
        self.setmode_cli.call_async(req)


from ament_index_python.packages import get_package_share_directory

# FastAPI Setup
app = FastAPI()

# Make sure web folder exists
try:
    pkg_share = get_package_share_directory('uav_mpc_planner')
    WEB_DIR = os.path.join(pkg_share, 'gcs_web')
except Exception:
    # Fallback if running outside ROS 2 workspace
    WEB_DIR = os.path.join(os.path.dirname(__file__), '..', 'gcs_web')

from fastapi.responses import RedirectResponse

app.mount("/static", StaticFiles(directory=WEB_DIR, html=True), name="static")

@app.get("/")
def read_root():
    return RedirectResponse(url="/static/index.html")

# WebSocket connections
connected_clients = []
video_clients = []

ros_node = None

@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()
    connected_clients.append(websocket)
    try:
        while True:
            data = await websocket.receive_text()
            msg = json.loads(data)
            if msg.get("type") == "chat":
                # Handle chat command
                reply = ros_node.handle_chat_command(msg.get("text", ""))
                # Send back the reply
                await websocket.send_text(json.dumps({
                    "type": "chat_reply",
                    "text": reply
                }))
    except WebSocketDisconnect:
        connected_clients.remove(websocket)

@app.websocket("/ws/video")
async def video_endpoint(websocket: WebSocket):
    await websocket.accept()
    video_clients.append(websocket)
    try:
        while True:
            # Just keep connection alive, we broadcast video asynchronously
            await websocket.receive_text()
    except WebSocketDisconnect:
        video_clients.remove(websocket)

async def broadcast_telemetry():
    while True:
        if connected_clients and ros_node:
            data = json.dumps({
                "type": "telemetry",
                "data": ros_node.telemetry
            })
            for client in connected_clients:
                try:
                    await client.send_text(data)
                except:
                    pass
        await asyncio.sleep(0.1) # 10Hz

async def broadcast_video():
    while True:
        if video_clients and ros_node and ros_node.latest_frame is not None:
            # Encode binary JPEG to base64
            b64 = base64.b64encode(ros_node.latest_frame.tobytes()).decode('utf-8')
            for client in video_clients:
                try:
                    await client.send_text(b64)
                except:
                    pass
        await asyncio.sleep(0.05) # 20Hz

@app.on_event("startup")
async def startup_event():
    asyncio.create_task(broadcast_telemetry())
    asyncio.create_task(broadcast_video())

def run_ros():
    rclpy.spin(ros_node)

def main():
    global ros_node
    rclpy.init()
    ros_node = GCSServerNode()
    
    # Run ROS spin in a separate thread so it doesn't block FastAPI (asyncio)
    ros_thread = threading.Thread(target=run_ros, daemon=True)
    ros_thread.start()
    
    print("🚀 GCS Smart Server started at http://localhost:8000/static/index.html")
    uvicorn.run(app, host="0.0.0.0", port=8000)

if __name__ == '__main__':
    main()
