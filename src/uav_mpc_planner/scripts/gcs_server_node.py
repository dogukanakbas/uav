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

from mission_planner.executor import ExecutionError, PlanExecutor, UnsupportedInstructionError
from mission_planner.llm_provider import RuleBasedLLMProvider
from mission_planner.planner import MissionPlanner, PlannerError
from mission_planner.ros_bridge import GCSNodeCommandAdapter

# Only "rule_based" is wired in today -- no LLM vendor/SDK has been chosen yet (see
# mission_planner/README.md, "Adding a real LLM provider"). Fail loudly on an
# unsupported value instead of silently falling back, so a typo/misconfiguration in
# deployment doesn't quietly downgrade the operator's command understanding.
_SUPPORTED_LLM_PROVIDERS = ("rule_based",)


def _build_mission_planner() -> MissionPlanner:
    provider_name = os.environ.get("UAV_LLM_PROVIDER", "rule_based")
    if provider_name != "rule_based":
        raise RuntimeError(
            f"UAV_LLM_PROVIDER={provider_name!r} is not implemented yet. "
            f"Supported values: {_SUPPORTED_LLM_PROVIDERS}. "
            "See src/uav_mpc_planner/scripts/mission_planner/README.md "
            "('Adding a real LLM provider') to wire one in."
        )
    return MissionPlanner(RuleBasedLLMProvider())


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

        # AI Mission Commander: free-text (TR/EN) -> MissionPlan -> drone calls.
        # See mission_planner/README.md for the full pipeline and SOLID rationale.
        self.mission_planner = _build_mission_planner()
        self.plan_executor = PlanExecutor()
        self.command_port = GCSNodeCommandAdapter(self)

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
        """Free-text (Turkish or English) -> MissionPlan -> drone instructions.

        Synchronous and side-effect-heavy on purpose (matches the rest of this
        class), but must never be awaited/called directly from the asyncio event
        loop -- see the `run_in_executor` call at the /ws handler below. Never
        raises: any failure in planning or execution is turned into an
        operator-facing message instead of crashing the caller.
        """
        try:
            plan = self.mission_planner.build_plan(text)
        except PlannerError as exc:
            self.get_logger().warning(f"Mission planner could not build a plan: {exc}")
            return (
                "Komut anlaşılamadı, lütfen tekrar deneyin. / "
                "Command not understood, please rephrase."
            )

        try:
            step_results = self.plan_executor.execute(plan, self.command_port)
        except (UnsupportedInstructionError, ExecutionError) as exc:
            self.get_logger().error(f"Mission plan execution failed: {exc}")
            return f"{plan.reply}\n{exc}"

        return "\n".join(part for part in [plan.reply, *step_results] if part)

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
                # handle_chat_command is synchronous and may eventually call out to a
                # real LLM over the network -- run it on a worker thread so it never
                # blocks this coroutine's event loop (which also drives telemetry/video
                # broadcast for every connected client).
                try:
                    loop = asyncio.get_running_loop()
                    reply = await loop.run_in_executor(
                        None, ros_node.handle_chat_command, msg.get("text", "")
                    )
                except Exception:
                    ros_node.get_logger().exception("Unexpected error handling chat command")
                    reply = "Bir hata oluştu, lütfen tekrar deneyin. / An error occurred, please try again."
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
