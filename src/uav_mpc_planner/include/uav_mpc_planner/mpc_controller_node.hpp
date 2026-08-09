#ifndef UAV_MPC_PLANNER__MPC_CONTROLLER_NODE_HPP_
#define UAV_MPC_PLANNER__MPC_CONTROLLER_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <std_msgs/msg/string.hpp>
#include <memory>
#include <mutex>
#include <vector>

#include "uav_mpc_planner/mpc_solver.hpp"

namespace uav_mpc_planner
{

class MpcControllerNode : public rclcpp::Node
{
public:
  explicit MpcControllerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  virtual ~MpcControllerNode();

private:
  void timer_callback();
  void mavros_state_cb(mavros_msgs::msg::State::ConstSharedPtr msg);
  void local_pose_cb(geometry_msgs::msg::PoseStamped::ConstSharedPtr msg);
  void local_vel_cb(geometry_msgs::msg::TwistStamped::ConstSharedPtr msg);
  void target_pose_cb(geometry_msgs::msg::PoseStamped::ConstSharedPtr msg);
  void gcs_waypoint_cb(geometry_msgs::msg::PoseStamped::ConstSharedPtr msg);
  void mission_mode_cb(std_msgs::msg::String::ConstSharedPtr msg);

  // Publishers
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr local_setpoint_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr local_vel_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr mpc_path_pub_;

  // Subscribers
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr local_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr local_vel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr target_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr gcs_waypoint_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mission_mode_sub_;

  // Timer (20 Hz)
  rclcpp::TimerBase::SharedPtr timer_;

  // State Variables
  mavros_msgs::msg::State current_state_;
  geometry_msgs::msg::PoseStamped current_pose_;
  geometry_msgs::msg::TwistStamped current_vel_;
  geometry_msgs::msg::PoseStamped target_pose_;
  
  bool pose_received_ = false;
  bool vel_received_ = false;
  bool target_received_ = false;
  rclcpp::Time last_target_time_;

  std::string mission_mode_ = "TRACK";
  geometry_msgs::msg::PoseStamped gcs_waypoint_;
  bool gcs_wp_received_ = false;
  
  // SCAN parameters
  double scan_start_time_ = 0.0;
  double scan_center_x_ = 0.0;
  double scan_center_y_ = 0.0;
  double scan_radius_ = 20.0; // 20m box

  // MPC Solver instance
  std::shared_ptr<MPCSolver> mpc_solver_;
  
  // Data synchronization
  std::mutex data_mutex_;
  
  // Failsafe PosHold (Hover) variables
  std::vector<double> hover_pos_;
  bool hovering_ = false;
};

}  // namespace uav_mpc_planner

#endif  // UAV_MPC_PLANNER__MPC_CONTROLLER_NODE_HPP_
