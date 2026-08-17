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

from mission_planner import mission_schema
from mission_planner.executor import ExecutionError, PlanExecutor, UnsupportedInstructionError
from mission_planner.llm_provider import RuleBasedLLMProvider
from mission_planner.mission_compiler import UnsupportedMissionStepError, compile_mission
from mission_planner.planner import MissionPlanner, PlannerError
from mission_planner.ros_bridge import GCSNodeCommandAdapter
from mission_planner.ros_bridge_px4_native import Px4NativeCommandAdapter
from mission_planner.schema import MissionPlan, SchemaError

# Only "rule_based" is wired in today -- no LLM vendor/SDK has been chosen yet (see
# mission_planner/README.md, "Adding a real LLM provider"). Fail loudly on an
# unsupported value instead of silently falling back, so a typo/misconfiguration in
# deployment doesn't quietly downgrade the operator's command understanding.
_SUPPORTED_LLM_PROVIDERS = ("rule_based",)

# Which DroneCommandPort implementation receives executed plans. "mavros" is the
# default and matches this file's original (pre-mission_planner) behavior exactly --
# uav_mpc_launch.py sets no UAV_STACK, so it is completely unaffected by this. See
# mission_planner/ros_bridge_px4_native.py for what "px4_native" actually supports today
# (only NAV_TO_POINT -- the swarm stack arms/takes off on its own already).
_SUPPORTED_UAV_STACKS = ("mavros", "px4_native")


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

        uav_stack = os.environ.get("UAV_STACK", "mavros")
        if uav_stack not in _SUPPORTED_UAV_STACKS:
            raise RuntimeError(
                f"UAV_STACK={uav_stack!r} is not recognized. Supported values: {_SUPPORTED_UAV_STACKS}."
            )
        # Read once, shared by the px4_native telemetry subscription below and the
        # Px4NativeCommandAdapter construction further down.
        target_ns = os.environ.get("UAV_TARGET_NS", "px4_1")

        # ROS 2 Subscriptions (MAVROS's own topics don't exist on the PX4-native stack,
        # so those two are skipped there -- but both have a PX4-native equivalent now:
        # mpc_python_node.py republishes its own position (NED->ENU converted) on
        # uav/local_position, and a simple "ARMED|<mission_state>" string on uav/status,
        # both specifically so this node doesn't need to import px4_msgs at all.
        # pose_cb's PoseStamped handling is identical either way, so it's reused as-is;
        # status_cb parses the px4_native-specific string format.
        if uav_stack == "mavros":
            self.create_subscription(PoseStamped, 'mavros/local_position/pose', self.pose_cb, 10)
            self.create_subscription(State, 'mavros/state', self.state_cb, 10)
        elif uav_stack == "px4_native":
            self.create_subscription(PoseStamped, f'/{target_ns}/uav/local_position', self.pose_cb, 10)
            self.create_subscription(String, f'/{target_ns}/uav/status', self.status_cb, 10)
        self.create_subscription(CompressedImage, 'uav/camera/image_compressed', self.image_cb, 10)

        # ROS 2 Publishers -- only meaningful for the MAVROS stack (GCSNodeCommandAdapter
        # publishes on these); Px4NativeCommandAdapter creates its own namespaced
        # publishers instead (see mission_planner/ros_bridge_px4_native.py).
        self.mode_pub = self.create_publisher(String, 'uav/mission_mode', 10)
        self.waypoint_pub = self.create_publisher(PoseStamped, 'uav/gcs_waypoint', 10)

        # ROS 2 Services (MAVROS only -- the PX4-native stack arms/takes off on its own,
        # see Px4NativeCommandAdapter.arm()/takeoff())
        if uav_stack == "mavros":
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

        # AI Mission Commander: free-text (TR/EN) or map-clicked points -> MissionPlan ->
        # drone calls. See mission_planner/README.md for the full pipeline and SOLID
        # rationale. UAV_STACK (above) picks which DroneCommandPort implementation
        # receives the executed plan.
        self.mission_planner = _build_mission_planner()
        self.plan_executor = PlanExecutor()
        if uav_stack == "px4_native":
            self.command_port = Px4NativeCommandAdapter(self, target_ns)
            self.get_logger().info(f"UAV_STACK=px4_native, commanding namespace '{target_ns}'.")
        else:
            self.command_port = GCSNodeCommandAdapter(self)

        self.get_logger().info("GCS ROS2 Node Initialized.")

    def pose_cb(self, msg):
        self.telemetry["altitude"] = msg.pose.position.z
        self.telemetry["x"] = msg.pose.position.x
        self.telemetry["y"] = msg.pose.position.y

    def state_cb(self, msg):
        self.telemetry["mode"] = msg.mode
        self.telemetry["armed"] = msg.armed

    def status_cb(self, msg):
        # px4_native counterpart to state_cb -- parses mpc_python_node.py's
        # "ARMED|<mission_state>" string (see uav/status). mission_state
        # (INIT/TAKEOFF/FLY/RETURN/LAND) is arguably more informative than a
        # MAVROS-style custom_mode string here, so it's used as-is for the "mode" chip.
        armed_label, _, mode_label = msg.data.partition("|")
        self.telemetry["armed"] = armed_label == "ARMED"
        self.telemetry["mode"] = mode_label or "UNKNOWN"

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
        return self._execute_plan_and_reply(plan)

    def handle_mission(self, steps):
        """Structured (non-text) mission input from the GCS web map's unified
        mission-builder panel -- an ordered list of step dicts
        (``{"kind": "GOTO_POINT"|"HOLD"|"SCAN_AREA", "params": {...}}``, see
        mission_planner/mission_schema.py). Bypasses the LLM/rule-based text pipeline
        entirely (mission_schema.parse_mission_steps -> mission_compiler.compile_mission);
        this is the "manual control" path that stays available independent of whichever
        LLMProvider handle_chat_command is using. Same synchronous / never-raises /
        run-in-executor contract as handle_chat_command -- see that method's docstring.
        """
        try:
            mission_steps = mission_schema.parse_mission_steps(steps)
            plan = compile_mission(mission_steps)
        except (SchemaError, UnsupportedMissionStepError) as exc:
            self.get_logger().warning(f"Mission could not be built: {exc}")
            return f"Görev oluşturulamadı: {exc} / Could not build mission: {exc}"
        return self._execute_plan_and_reply(plan)

    def _execute_plan_and_reply(self, plan: MissionPlan) -> str:
        """Shared by handle_chat_command and handle_mission: execute an
        already-validated plan and compose the operator-facing reply, regardless of
        which path produced the plan."""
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
            reply = None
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
            elif msg.get("type") == "mission":
                # Map-built mission (manual control path, an ordered list of
                # GOTO_POINT/HOLD/SCAN_AREA steps) -- same non-blocking treatment as
                # chat, same reply channel so the existing chat log doubles as the
                # mission log for free. A coverage-pattern SCAN_AREA step can take a
                # while to fly (WAYPOINT_SEQUENCE blocks until each point is reached),
                # so this reply may arrive well after the mission was sent -- see
                # ROADMAP.md for the known "no progress streaming yet" UX gap.
                try:
                    loop = asyncio.get_running_loop()
                    reply = await loop.run_in_executor(
                        None, ros_node.handle_mission, msg.get("steps", [])
                    )
                except Exception:
                    ros_node.get_logger().exception("Unexpected error handling mission")
                    reply = "Bir hata oluştu, lütfen tekrar deneyin. / An error occurred, please try again."
            if reply is not None:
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
    
    # Bind to loopback by default: the /ws chat endpoint accepts arm/takeoff/kamikaze
    # commands with zero authentication, so it must never be reachable directly from
    # the public internet. Reach it from another machine via an SSH local port
    # forward instead of opening this port -- e.g. from your workstation:
    #   ssh -L 8000:127.0.0.1:8000 <user>@<server>
    # then browse http://localhost:8000/static/index.html on your own machine.
    # GCS_HOST only exists as an explicit opt-out for setups that put a real
    # authenticating reverse proxy in front of this server -- do not set it to
    # 0.0.0.0 to expose this port directly.
    host = os.environ.get("GCS_HOST", "127.0.0.1")
    port = int(os.environ.get("GCS_PORT", "8000"))
    print(f"🚀 GCS Smart Server started at http://{host}:{port}/static/index.html")
    uvicorn.run(app, host=host, port=port)

if __name__ == '__main__':
    main()
