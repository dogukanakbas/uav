#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

# PX4 Messages
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleStatus, VehicleOdometry
# Standard ROS Messages
from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import String
import numpy as np
import time
import math

from mpc_solver import MPCSolver
# Pure logic, deliberately kept out of this file (which imports rclpy/px4_msgs
# unconditionally) so it stays unit-testable without ROS installed -- see
# mission_planner/fly_target.py and mission_planner/tests/test_fly_target.py.
from mission_planner.fly_target import select_fly_target

class MpcPythonNode(Node):
    def __init__(self):
        super().__init__('mpc_python_node')
        
        # QoS Profile for PX4
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Publishers
        self.offboard_control_mode_publisher = self.create_publisher(
            OffboardControlMode, 'fmu/in/offboard_control_mode', qos_profile)
        self.trajectory_setpoint_publisher = self.create_publisher(
            TrajectorySetpoint, 'fmu/in/trajectory_setpoint', qos_profile)
        self.vehicle_command_publisher = self.create_publisher(
            VehicleCommand, 'fmu/in/vehicle_command', qos_profile)

        # Subscribers
        self.vehicle_status_subscriber = self.create_subscription(
            VehicleStatus, 'fmu/out/vehicle_status_v4', self.vehicle_status_callback, qos_profile)
        self.vehicle_odometry_subscriber = self.create_subscription(
            VehicleOdometry, 'fmu/out/vehicle_odometry', self.vehicle_odometry_callback, qos_profile)
        
        # Subscribe to YOLO target detections
        self.target_subscriber = self.create_subscription(
            Point, 'yolo_target', self.target_callback, 10)

        # External mission command channel (GCS chat / map-clicked waypoints, via
        # mission_planner's Px4NativeCommandAdapter -- see select_fly_target() above).
        # Same relative topic names the MAVROS stack uses; namespaced per-drone here by
        # swarm_launch.py's PushRosNamespace, same as target_subscriber above. Entirely
        # optional -- if nothing is ever published here, this node behaves exactly as
        # before (its own built-in demo mission).
        self.mission_mode_subscriber = self.create_subscription(
            String, 'uav/mission_mode', self.mission_mode_callback, 10)
        self.gcs_waypoint_subscriber = self.create_subscription(
            PoseStamped, 'uav/gcs_waypoint', self.gcs_waypoint_callback, 10)
        self.mission_mode = None
        self.gcs_waypoint_ned = None
        self.gcs_waypoint_time = None

        # Publishes this drone's current position for Px4NativeCommandAdapter's
        # get_local_position() (needed for relative GOTO commands, e.g. "10 metre ileri
        # git") -- same relative topic name / namespacing as the subscriptions above,
        # and same NED->ENU convention as gcs_waypoint_callback (mirrored, not reused,
        # since this direction negates z on the way *out*).
        self.local_position_pub = self.create_publisher(PoseStamped, 'uav/local_position', 10)

        # Publishes a simple "ARMED|<mission_state>" string so GCSServerNode's telemetry
        # dict (mode/armed chips on the GCS web UI) can be filled in for
        # UAV_STACK=px4_native without gcs_server_node.py needing to import px4_msgs at
        # all -- same "translate to a plain ROS type, republish" pattern as
        # local_position_pub above, just for arming/mission-state instead of position.
        self.status_pub = self.create_publisher(String, 'uav/status', 10)

        # Initialize MPC Solver
        self.mpc = MPCSolver(dt=0.1, N=15)
        
        # State variables
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX
        self.arming_state = VehicleStatus.ARMING_STATE_DISARMED
        self.current_pos = np.zeros(3)
        self.current_vel = np.zeros(3)
        self.target_pos = np.array([10.0, 10.0, -5.0]) # Default mission target (z is down in NED)
        self.obstacle_pos = np.array([5.0, 5.0, -5.0]) # Example obstacle
        
        self.mission_state = "INIT" # INIT -> TAKEOFF -> FLY -> RETURN -> LAND
        self.start_time = time.time()
        self.takeoff_alt = -5.0 # 5 meters up (NED)
        
        # Timer (10 Hz)
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.get_logger().info("MPC PX4 Offboard Node Started (Independent Mission Mode).")
        
        # Extract drone ID from namespace (e.g. '/px4_1' -> 1)
        ns = self.get_namespace()
        try:
            self.drone_id = int(ns.split('_')[-1])
        except ValueError:
            self.drone_id = 1
            self.get_logger().warn(f"Could not parse drone ID from namespace {ns}, defaulting to 1")

    def vehicle_status_callback(self, msg):
        self.nav_state = msg.nav_state
        self.arming_state = msg.arming_state

        status_msg = String()
        armed_label = "ARMED" if self.arming_state == VehicleStatus.ARMING_STATE_ARMED else "DISARMED"
        status_msg.data = f"{armed_label}|{self.mission_state}"
        self.status_pub.publish(status_msg)

    def vehicle_odometry_callback(self, msg):
        self.px4_timestamp = msg.timestamp
        # PX4 uses NED (North, East, Down) coordinate system
        self.current_pos[0] = msg.position[0]
        self.current_pos[1] = msg.position[1]
        self.current_pos[2] = msg.position[2]
        self.current_vel[0] = msg.velocity[0]
        self.current_vel[1] = msg.velocity[1]
        self.current_vel[2] = msg.velocity[2]

        # Republish position in the ENU-style convention uav/gcs_waypoint already uses
        # (+z = up, matches mavros/local_position/pose) so Px4NativeCommandAdapter can
        # compute relative GOTO offsets without knowing this node speaks NED internally.
        position_msg = PoseStamped()
        position_msg.header.stamp = self.get_clock().now().to_msg()
        position_msg.header.frame_id = "map"
        position_msg.pose.position.x = float(self.current_pos[0])
        position_msg.pose.position.y = float(self.current_pos[1])
        position_msg.pose.position.z = -float(self.current_pos[2])
        self.local_position_pub.publish(position_msg)

    def target_callback(self, msg):
        # Dynamically update obstacle or target based on vision
        # For this example, let's treat it as an obstacle we detected
        self.obstacle_pos = np.array([msg.x, msg.y, msg.z])

    def mission_mode_callback(self, msg):
        self.mission_mode = msg.data.upper()

    def gcs_waypoint_callback(self, msg):
        # uav/gcs_waypoint is ENU-style on the MAVROS side (+z = up, matches
        # mavros/local_position/pose) -- this node's own current_pos/target_pos are NED
        # (+z = down, see self.takeoff_alt = -5.0), so z must be negated on the way in.
        self.gcs_waypoint_ned = np.array([
            msg.pose.position.x,
            msg.pose.position.y,
            -msg.pose.position.z,
        ])
        self.gcs_waypoint_time = time.time()

    def arm(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        self.get_logger().info('Arming command sent')

    def disarm(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)
        self.get_logger().info('Disarming command sent')

    def set_offboard_mode(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
        self.get_logger().info('Setting Offboard mode')

    def publish_vehicle_command(self, command, **params):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = params.get("param1", 0.0)
        msg.param2 = params.get("param2", 0.0)
        msg.param3 = params.get("param3", 0.0)
        msg.param4 = params.get("param4", 0.0)
        msg.param5 = params.get("param5", 0.0)
        msg.param6 = params.get("param6", 0.0)
        msg.param7 = params.get("param7", 0.0)
        msg.target_system = self.drone_id + 1
        msg.target_component = 1
        msg.source_system = 255
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = getattr(self, "px4_timestamp", 0)
        self.vehicle_command_publisher.publish(msg)

    def publish_offboard_control_heartbeat(self):
        # Must be sent constantly to keep offboard mode alive
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = True
        msg.acceleration = True
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = getattr(self, "px4_timestamp", 0)
        self.offboard_control_mode_publisher.publish(msg)

    def timer_callback(self):
        # Always publish heartbeat
        self.publish_offboard_control_heartbeat()

        t_elapsed = time.time() - self.start_time

        # STATE MACHINE: Independent from GCS
        if self.mission_state == "INIT":
            # Must publish setpoints before PX4 accepts offboard mode
            msg = TrajectorySetpoint()
            msg.position = [float(self.current_pos[0]), float(self.current_pos[1]), float(self.takeoff_alt)]
            msg.velocity = [0.0, 0.0, 0.0]
            msg.acceleration = [0.0, 0.0, 0.0]
            msg.yaw = 0.0
            msg.timestamp = getattr(self, "px4_timestamp", 0)
            self.trajectory_setpoint_publisher.publish(msg)
            
            # Wait a few seconds for sensors to initialize, then send commands every ~1s
            if t_elapsed > 5.0:
                if not hasattr(self, "_cmd_counter"):
                    self._cmd_counter = 0
                self._cmd_counter += 1
                
                # Send offboard + arm commands every 10 cycles (= 1 second at 10Hz)
                if self._cmd_counter % 10 == 0:
                    if self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                        self.set_offboard_mode()
                    if self.arming_state != VehicleStatus.ARMING_STATE_ARMED:
                        self.arm()
                    
                if self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD and self.arming_state == VehicleStatus.ARMING_STATE_ARMED:
                    self.mission_state = "TAKEOFF"
                    self.get_logger().info("Mission Phase: TAKEOFF")

        elif self.mission_state == "TAKEOFF":
            # Just go straight up
            self.target_pos = np.array([self.current_pos[0], self.current_pos[1], self.takeoff_alt])
            if abs(self.current_pos[2] - self.takeoff_alt) < 0.5:
                self.mission_state = "FLY"
                # Set actual mission target
                self.target_pos = np.array([20.0, 20.0, self.takeoff_alt])
                self.get_logger().info("Mission Phase: FLY TO TARGET")

        elif self.mission_state == "FLY":
            # Re-evaluate the target every tick (not just once at the TAKEOFF->FLY
            # transition) so a NAV_TO_POINT command arriving mid-flight redirects
            # immediately -- falls back to the original hardcoded demo target when no
            # fresh external command has been received. See select_fly_target() above.
            default_target = np.array([20.0, 20.0, self.takeoff_alt])
            self.target_pos = select_fly_target(
                self.mission_mode, self.gcs_waypoint_ned, self.gcs_waypoint_time,
                default_target, time.time(),
            )

            # Log once per actual change (not every 10Hz tick) whenever the FLY target
            # moves -- either between the built-in demo target and an externally
            # commanded GCS target, or from one GCS point to the next within a
            # WAYPOINT_SEQUENCE -- lets a GOTO_POINT/NAV_TO_POINT/SCAN_AREA command's
            # effect be confirmed straight from this log (tail -f + grep "GCS target"),
            # instead of needing a separate uav/local_position subscriber, which proved
            # unreliable to stand up ad hoc under load during the Aug 16 smoke test
            # (see ROADMAP.md). Originally only logged the default<->external boundary
            # (missed intermediate points in a multi-point sequence); widened Aug 17 to
            # fire on every distinct target so each point in a coverage flight shows up
            # individually.
            target_changed = not np.array_equal(self.target_pos, getattr(self, "_last_logged_target", None))
            if target_changed:
                was_using_gcs_target = getattr(self, "_using_gcs_target", False)
                using_gcs_target = not np.array_equal(self.target_pos, default_target)
                if using_gcs_target:
                    self.get_logger().info(f"GCS target adopted: {self.target_pos.tolist()}")
                elif was_using_gcs_target:
                    self.get_logger().info("GCS target expired -- resuming default target.")
                self._using_gcs_target = using_gcs_target
                self._last_logged_target = self.target_pos.copy()

            # Check if reached target
            dist = np.linalg.norm(self.current_pos[0:2] - self.target_pos[0:2])
            if dist < 1.0:
                self.get_logger().info("Target Reached! Returning home...")
                self.target_pos = np.array([0.0, 0.0, self.takeoff_alt])
                self.mission_state = "RETURN"

        elif self.mission_state == "RETURN":
            dist = np.linalg.norm(self.current_pos[0:2] - self.target_pos[0:2])
            if dist < 1.0:
                self.get_logger().info("Home Reached. Landing...")
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.mission_state = "LAND"

        # --- MPC CALCULATION ---
        if self.mission_state in ["TAKEOFF", "FLY", "RETURN"]:
            # State vector: [px, py, pz, vx, vy, vz]
            x_current = np.concatenate([self.current_pos, self.current_vel])
            
            # Create a simple straight-line reference trajectory to the target
            traj = np.tile(self.target_pos.reshape(3,1), (1, self.mpc.N))
            
            # Solve MPC
            try:
                u_opt, x_opt = self.mpc.solve(x_current, traj, self.obstacle_pos)
            except Exception as e:
                self.get_logger().warn(f"MPC failed: {e}")
                u_opt = np.zeros(3)
                x_opt = np.tile(x_current.reshape(6,1), (1, self.mpc.N+1))
            
            # Extract next desired state from MPC trajectory (step 1)
            next_pos = x_opt[0:3, 1]
            next_vel = x_opt[3:6, 1]
            next_acc = u_opt

            # Send to PX4
            msg = TrajectorySetpoint()
            msg.position = [float(next_pos[0]), float(next_pos[1]), float(next_pos[2])]
            msg.velocity = [float(next_vel[0]), float(next_vel[1]), float(next_vel[2])]
            msg.acceleration = [float(next_acc[0]), float(next_acc[1]), float(next_acc[2])]
            msg.yaw = float(math.atan2(next_vel[1], next_vel[0])) # point nose to velocity
            msg.timestamp = getattr(self, "px4_timestamp", 0)
            self.trajectory_setpoint_publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = MpcPythonNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
