#include "uav_mpc_planner/mpc_controller_node.hpp"
#include <chrono>

using namespace std::chrono_literals;

namespace uav_mpc_planner
{

MpcControllerNode::MpcControllerNode(const rclcpp::NodeOptions & options)
: Node("mpc_controller_node", options)
{
  this->declare_parameter("horizon", 20);
  this->declare_parameter("dt", 0.05);
  
  int N = this->get_parameter("horizon").as_int();
  double dt = this->get_parameter("dt").as_double();

  // Initialize CasADi Solver
  mpc_solver_ = std::make_shared<MPCSolver>(dt, N);

  // QoS profile for real-time MAVROS communication
  rclcpp::QoS qos(10);
  qos.best_effort();
  
  // QoS for Setpoints is strictly reliable 
  rclcpp::QoS setpoint_qos(10);
  setpoint_qos.reliable();

  // Publishers
  local_setpoint_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "mavros/setpoint_position/local", setpoint_qos);
      
  local_vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
      "mavros/setpoint_velocity/cmd_vel", setpoint_qos);
      
  mpc_path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
      "uav/mpc_predicted_path", setpoint_qos);

  // Subscribers
  state_sub_ = this->create_subscription<mavros_msgs::msg::State>(
      "mavros/state", qos, std::bind(&MpcControllerNode::mavros_state_cb, this, std::placeholders::_1));
      
  local_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "mavros/local_position/pose", qos, std::bind(&MpcControllerNode::local_pose_cb, this, std::placeholders::_1));
      
  local_vel_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      "mavros/local_position/velocity_local", qos, std::bind(&MpcControllerNode::local_vel_cb, this, std::placeholders::_1));
      
  target_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "uav/target_estimated_pose", qos, std::bind(&MpcControllerNode::target_pose_cb, this, std::placeholders::_1));
      
  gcs_waypoint_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "uav/gcs_waypoint", qos, std::bind(&MpcControllerNode::gcs_waypoint_cb, this, std::placeholders::_1));

  mission_mode_sub_ = this->create_subscription<std_msgs::msg::String>(
      "uav/mission_mode", qos, std::bind(&MpcControllerNode::mission_mode_cb, this, std::placeholders::_1));

  // 20 Hz timer (50 ms)
  timer_ = this->create_wall_timer(
    50ms, std::bind(&MpcControllerNode::timer_callback, this));
    
  RCLCPP_INFO(this->get_logger(), "Real-time MPC Controller Node initialized. Waiting for MAVROS & Target data...");
}

MpcControllerNode::~MpcControllerNode()
{
}

void MpcControllerNode::mavros_state_cb(mavros_msgs::msg::State::ConstSharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    current_state_ = *msg;
}

void MpcControllerNode::local_pose_cb(geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    current_pose_ = *msg;
    pose_received_ = true;
}

void MpcControllerNode::local_vel_cb(geometry_msgs::msg::TwistStamped::ConstSharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    current_vel_ = *msg;
    vel_received_ = true;
}

void MpcControllerNode::target_pose_cb(geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    target_pose_ = *msg;
    target_received_ = true;
    last_target_time_ = this->now();
}

void MpcControllerNode::gcs_waypoint_cb(geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    gcs_waypoint_ = *msg;
    gcs_wp_received_ = true;
}

void MpcControllerNode::mission_mode_cb(std_msgs::msg::String::ConstSharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (mission_mode_ != msg->data) {
        mission_mode_ = msg->data;
        if (mission_mode_ == "SCAN") {
            scan_start_time_ = this->now().seconds();
            scan_center_x_ = current_pose_.pose.position.x;
            scan_center_y_ = current_pose_.pose.position.y;
        }
    }
}

void MpcControllerNode::timer_callback()
{
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!pose_received_ || !vel_received_ || !current_state_.connected) {
        // Cannot do anything without position, velocity, or MAVROS connection
        return;
    }

    geometry_msgs::msg::PoseStamped setpoint;
    setpoint.header.stamp = this->now();
    setpoint.header.frame_id = "map"; // Standard MAVROS local frame

    // 1. Target Timeout / Loss Check based on Mission Mode
    bool target_lost = false;
    geometry_msgs::msg::PoseStamped mpc_target = target_pose_; // Default to YOLO target
    
    if (mission_mode_ == "TRACK" || mission_mode_ == "KAMIKAZE") {
        if (target_received_) {
            auto time_diff = this->now() - last_target_time_;
            if (time_diff.seconds() > 1.0) target_lost = true;
        } else {
            target_lost = true;
        }
    } else if (mission_mode_ == "GOTO") {
        if (!gcs_wp_received_) {
            target_lost = true;
        } else {
            mpc_target = gcs_waypoint_;
        }
    } else if (mission_mode_ == "SCAN") {
        // Generate Figure-8 search pattern automatically
        double t = this->now().seconds() - scan_start_time_;
        mpc_target.pose.position.x = scan_center_x_ + scan_radius_ * std::sin(t * 0.4);
        mpc_target.pose.position.y = scan_center_y_ + (scan_radius_ / 2.0) * std::sin(t * 0.2);
        mpc_target.pose.position.z = 8.0; // Maintain 8m search altitude
    }

    // 2. Safety Hover (PosHold) Mode
    if (target_lost) {
        if (!hovering_) {
            // Lock hover position to current pose
            hover_pos_ = {current_pose_.pose.position.x, current_pose_.pose.position.y, current_pose_.pose.position.z};
            hovering_ = true;
        }
        
        // When hovering, we command ZERO velocity setpoint directly
        geometry_msgs::msg::TwistStamped vel_sp;
        vel_sp.header.stamp = this->now();
        vel_sp.header.frame_id = "map";
        vel_sp.twist.linear.x = 0.0;
        vel_sp.twist.linear.y = 0.0;
        vel_sp.twist.linear.z = 0.0;
        local_vel_pub_->publish(vel_sp);
        
        // Also publish position to be safe (PX4 might be in posctrl)
        setpoint.pose.position.x = hover_pos_[0];
        setpoint.pose.position.y = hover_pos_[1];
        setpoint.pose.position.z = hover_pos_[2];
        local_setpoint_pub_->publish(setpoint);
        return;
    }

    // Target is valid, run MPC
    hovering_ = false;
    
    // Prepare states (with actual velocity!)
    std::vector<double> current_state = {
        current_pose_.pose.position.x,
        current_pose_.pose.position.y,
        current_pose_.pose.position.z,
        current_vel_.twist.linear.x,
        current_vel_.twist.linear.y,
        current_vel_.twist.linear.z
    };

    // Prepare target trajectory (Assume static over the horizon N)
    int N = this->get_parameter("horizon").as_int();
    std::vector<std::vector<double>> target_traj(N, std::vector<double>(3));
    for (int i = 0; i < N; ++i) {
        target_traj[i][0] = mpc_target.pose.position.x;
        target_traj[i][1] = mpc_target.pose.position.y;
        target_traj[i][2] = mpc_target.pose.position.z;
    }

    // Dummy static obstacle placed away from operations
    std::vector<double> obs_pos = {1000.0, 1000.0, 1000.0};

    // 3. MPC Execution
    try {
        // solve() returns the optimal control input [ax, ay, az]
        std::vector<double> u_opt = mpc_solver_->solve(current_state, target_traj, obs_pos);
        
        // MPC gives us optimal acceleration. We integrate it by 1 dt to send as Velocity Setpoint.
        // v_{k+1} = v_k + a_k * dt
        double dt = this->get_parameter("dt").as_double();
        double next_vx = current_state[3] + u_opt[0] * dt;
        double next_vy = current_state[4] + u_opt[1] * dt;
        double next_vz = current_state[5] + u_opt[2] * dt;

        geometry_msgs::msg::TwistStamped vel_sp;
        vel_sp.header.stamp = this->now();
        vel_sp.header.frame_id = "map";
        vel_sp.twist.linear.x = next_vx;
        vel_sp.twist.linear.y = next_vy;
        vel_sp.twist.linear.z = next_vz;

        // Publish velocity setpoint to MAVROS
        local_vel_pub_->publish(vel_sp);

        // 4. RViz Visualization (Predicted Path)
        nav_msgs::msg::Path path_msg;
        path_msg.header.stamp = this->now();
        path_msg.header.frame_id = "map";
        
        geometry_msgs::msg::PoseStamped next_pose = setpoint;
        path_msg.poses.push_back(next_pose);
        
        mpc_path_pub_->publish(path_msg);

    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "CasADi MPC Solver failed: %s. Initiating Emergency Hover.", e.what());
        
        geometry_msgs::msg::TwistStamped vel_sp;
        vel_sp.header.stamp = this->now();
        vel_sp.header.frame_id = "map";
        vel_sp.twist.linear.x = 0.0;
        vel_sp.twist.linear.y = 0.0;
        vel_sp.twist.linear.z = 0.0;
        local_vel_pub_->publish(vel_sp);
    }
}

}  // namespace uav_mpc_planner

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<uav_mpc_planner::MpcControllerNode>());
  rclcpp::shutdown();
  return 0;
}
