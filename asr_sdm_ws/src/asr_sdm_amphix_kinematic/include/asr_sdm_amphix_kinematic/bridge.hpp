// Replay complete source kinematic snapshots; never integrate robot motion here.
#ifndef ASR_SDM_AMPHIX_KINEMATIC__BRIDGE_HPP_
#define ASR_SDM_AMPHIX_KINEMATIC__BRIDGE_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "asr_sdm_amphix_kinematic/scene.hpp"

namespace asr_sdm_amphix_kinematic
{

using Quaternion = std::array<double, 4>;  // x, y, z, w
using Vector3 = std::array<double, 3>;

Quaternion quaternion_product(const Quaternion & a, const Quaternion & b);
Vector3 rotate(const Quaternion & q, const Vector3 & v);
std::int64_t stamp_ns(const builtin_interfaces::msg::Time & stamp);

class KinematicBridge : public rclcpp::Node
{
public:
  KinematicBridge();

private:
  void set_status(const std::string & value);
  void store(const std::string & source, const sensor_msgs::msg::JointState & msg);
  void store(const std::string & source, const nav_msgs::msg::Odometry & msg);
  void on_joints(const sensor_msgs::msg::JointState::SharedPtr msg);
  void on_odom(const nav_msgs::msg::Odometry::SharedPtr msg);
  void update();

  std::vector<std::string> link_names_;
  std::vector<std::string> joint_names_;
  std::string prefix_{"asr_sdm_kinematic/"};
  double timeout_{0.3};

  std::chrono::steady_clock::time_point start_time_{std::chrono::steady_clock::now()};

  std::deque<sensor_msgs::msg::JointState> joints_;
  std::deque<nav_msgs::msg::Odometry> odometry_;

  std::map<std::string, std::optional<std::chrono::steady_clock::time_point>> progress_;
  std::map<std::string, std::int64_t> stamps_;
  std::map<std::string, bool> valid_;

  std::int64_t last_published_{0};
  std::string status_;

  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;

  std::map<std::string, rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr> pose_pubs_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr root_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace asr_sdm_amphix_kinematic

#endif  // ASR_SDM_AMPHIX_KINEMATIC__BRIDGE_HPP_
