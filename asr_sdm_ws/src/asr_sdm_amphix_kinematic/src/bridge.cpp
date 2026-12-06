// Replay complete source kinematic snapshots; never integrate robot motion here.
#include "asr_sdm_amphix_kinematic/bridge.hpp"

#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/transform_listener.h>

#include <geometry_msgs/msg/transform_stamped.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <exception>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace asr_sdm_amphix_kinematic
{
namespace
{

constexpr std::size_t kHistoryDepth = 20;
constexpr std::size_t kExpectedJoints = 14;
constexpr std::int64_t kStampToleranceNs = 30'000'000;
constexpr std::int64_t kFutureToleranceNs = 50'000'000;
constexpr double kTimerPeriodSeconds = 0.02;
constexpr double kTransformCacheSeconds = 3.0;

bool all_finite(const std::vector<double> & values)
{
  return std::all_of(values.begin(), values.end(), [](double value) {
           return std::isfinite(value);
         });
}

template<typename Message>
void push_bounded(std::deque<Message> & history, const Message & msg)
{
  if (history.size() >= kHistoryDepth) {
    history.pop_front();
  }
  history.push_back(msg);
}

}  // namespace

Quaternion quaternion_product(const Quaternion & a, const Quaternion & b)
{
  const double x = a[0], y = a[1], z = a[2], w = a[3];
  const double i = b[0], j = b[1], k = b[2], s = b[3];
  return {
    w * i + x * s + y * k - z * j,
    w * j - x * k + y * s + z * i,
    w * k + x * j - y * i + z * s,
    w * s - x * i - y * j - z * k};
}

Vector3 rotate(const Quaternion & q, const Vector3 & v)
{
  const double x = q[0], y = q[1], z = q[2], w = q[3];
  const double a = v[0], b = v[1], c = v[2];
  const double t0 = 2.0 * (y * c - z * b);
  const double t1 = 2.0 * (z * a - x * c);
  const double t2 = 2.0 * (x * b - y * a);
  return {
    a + w * t0 + y * t2 - z * t1,
    b + w * t1 + z * t0 - x * t2,
    c + w * t2 + x * t1 - y * t0};
}

std::int64_t stamp_ns(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<std::int64_t>(stamp.sec) * 1'000'000'000LL +
         static_cast<std::int64_t>(stamp.nanosec);
}

KinematicBridge::KinematicBridge()
: rclcpp::Node("asr_sdm_kinematic_bridge")
{
  const std::string description = this->declare_parameter<std::string>("robot_description", "");
  const UrdfVisuals parsed = visuals_from_urdf(description);
  joint_names_ = parsed.active_joints;
  link_names_.reserve(parsed.visuals.size());
  for (const Visual & visual : parsed.visuals) {
    link_names_.push_back(visual.link_name);
  }

  timeout_ = this->declare_parameter<double>("source_timeout", 0.3);
  if (!std::isfinite(timeout_) || timeout_ <= 0.0) {
    throw std::invalid_argument("source_timeout must be finite and positive");
  }

  progress_["joints"] = std::nullopt;
  progress_["odom"] = std::nullopt;
  stamps_["joints"] = 0;
  stamps_["odom"] = 0;
  valid_["joints"] = false;
  valid_["odom"] = false;

  buffer_ = std::make_unique<tf2_ros::Buffer>(
    this->get_clock(), tf2::durationFromSec(kTransformCacheSeconds));
  listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_, this);

  for (const std::string & name : link_names_) {
    pose_pubs_[name] = this->create_publisher<nav_msgs::msg::Odometry>(
      "/asr_sdm/kinematic/link_pose/" + name, 1);
  }
  root_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/asr_sdm/kinematic/odometry", 1);
  status_pub_ = this->create_publisher<std_msgs::msg::String>("/asr_sdm/kinematic/status", 1);

  joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "/control/joint_states", 10,
    [this](sensor_msgs::msg::JointState::SharedPtr msg) {on_joints(std::move(msg));});
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/control/asr_sdm/odom", 10,
    [this](nav_msgs::msg::Odometry::SharedPtr msg) {on_odom(std::move(msg));});

  timer_ = this->create_wall_timer(
    std::chrono::duration<double>(kTimerPeriodSeconds), [this]() {update();});

  set_status("waiting_source");
}

void KinematicBridge::set_status(const std::string & value)
{
  if (value != status_) {
    RCLCPP_INFO(this->get_logger(), "%s", value.c_str());
    status_ = value;
  }
  std_msgs::msg::String message;
  message.data = value;
  status_pub_->publish(message);
}

void KinematicBridge::store(const std::string & source, const sensor_msgs::msg::JointState & msg)
{
  const std::int64_t stamp = stamp_ns(msg.header.stamp);
  const std::int64_t previous = stamps_[source];
  if (stamp <= 0 || stamp < previous) {
    joints_.clear();
    odometry_.clear();
    last_published_ = 0;
    valid_[source] = false;
    stamps_[source] = stamp;
    set_status("invalid_stamp");
    return;
  }
  if (stamp == previous) {
    return;
  }
  stamps_[source] = stamp;
  progress_[source] = std::chrono::steady_clock::now();
  valid_[source] = true;
  push_bounded(joints_, msg);
}

void KinematicBridge::store(const std::string & source, const nav_msgs::msg::Odometry & msg)
{
  const std::int64_t stamp = stamp_ns(msg.header.stamp);
  const std::int64_t previous = stamps_[source];
  if (stamp <= 0 || stamp < previous) {
    joints_.clear();
    odometry_.clear();
    last_published_ = 0;
    valid_[source] = false;
    stamps_[source] = stamp;
    set_status("invalid_stamp");
    return;
  }
  if (stamp == previous) {
    return;
  }
  stamps_[source] = stamp;
  progress_[source] = std::chrono::steady_clock::now();
  valid_[source] = true;
  push_bounded(odometry_, msg);
}

void KinematicBridge::on_joints(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  std::vector<std::string> names = msg->name;
  std::vector<std::string> expected = joint_names_;
  std::sort(names.begin(), names.end());
  std::sort(expected.begin(), expected.end());

  std::vector<double> values = msg->position;
  values.insert(values.end(), msg->velocity.begin(), msg->velocity.end());

  if (msg->name.size() != kExpectedJoints || names != expected ||
    msg->position.size() != kExpectedJoints || msg->velocity.size() != kExpectedJoints ||
    !all_finite(values))
  {
    valid_["joints"] = false;
    set_status("invalid_joints");
    return;
  }
  store("joints", *msg);
}

void KinematicBridge::on_odom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  const auto & p = msg->pose.pose.position;
  const auto & q = msg->pose.pose.orientation;
  const auto & t = msg->twist.twist;
  const std::vector<double> values{
    p.x, p.y, p.z, q.x, q.y, q.z, q.w,
    t.linear.x, t.linear.y, t.linear.z, t.angular.x, t.angular.y, t.angular.z};
  const double q_norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));

  if (msg->header.frame_id != "world" || msg->child_frame_id != "base" ||
    !all_finite(values) || q_norm < 1.0e-6 || q_norm > 2.0)
  {
    valid_["odom"] = false;
    set_status("invalid_odometry");
    return;
  }
  store("odom", *msg);
}

void KinematicBridge::update()
{
  const auto now = std::chrono::steady_clock::now();
  if (!(valid_["joints"] && valid_["odom"])) {
    const bool have_progress = progress_["joints"].has_value() && progress_["odom"].has_value();
    set_status(have_progress ? "invalid_source" : "waiting_source");
    return;
  }

  const std::int64_t source_now = this->now().nanoseconds();
  const auto exceeded = [&](const std::string & source) {
      return now - progress_[source].value() > std::chrono::duration<double>(timeout_);
    };
  const auto out_of_window = [&](const std::string & source) {
      const auto delta = source_now - stamps_[source];
      return delta < -kFutureToleranceNs ||
             static_cast<double>(delta) > timeout_ * 1.0e9;
    };
  if (exceeded("joints") || exceeded("odom") || out_of_window("joints") ||
    out_of_window("odom"))
  {
    set_status("stale_source");
    return;
  }

  if (joints_.empty() || odometry_.empty()) {
    set_status("waiting_source");
    return;
  }

  for (auto current = joints_.rbegin(); current != joints_.rend(); ++current) {
    const std::int64_t stamp = stamp_ns(current->header.stamp);
    if (stamp <= last_published_) {
      break;
    }

    auto root = odometry_.begin();
    std::int64_t best = std::llabs(stamp_ns(root->header.stamp) - stamp);
    for (auto candidate = std::next(odometry_.begin()); candidate != odometry_.end();
      ++candidate)
    {
      const std::int64_t distance = std::llabs(stamp_ns(candidate->header.stamp) - stamp);
      if (distance < best) {
        best = distance;
        root = candidate;
      }
    }
    if (best > kStampToleranceNs) {
      continue;
    }

    const rclcpp::Time lookup_time(current->header.stamp, RCL_ROS_TIME);
    std::vector<geometry_msgs::msg::TransformStamped> transforms;
    transforms.reserve(link_names_.size());
    bool have_all = true;
    for (const std::string & name : link_names_) {
      try {
        transforms.push_back(
          buffer_->lookupTransform(prefix_ + "base", prefix_ + name, lookup_time));
      } catch (const tf2::TransformException &) {
        have_all = false;
        break;
      }
    }
    if (!have_all) {
      continue;
    }

    const auto & position = root->pose.pose.position;
    const auto & orientation = root->pose.pose.orientation;
    const double norm = std::hypot(
      std::hypot(orientation.x, orientation.y), std::hypot(orientation.z, orientation.w));
    const Quaternion q_up{
      orientation.x / norm, orientation.y / norm, orientation.z / norm, orientation.w / norm};
    // Change the world basis only; preserve every URDF body's local mesh axes.
    const Quaternion q_ned = quaternion_product({1.0, 0.0, 0.0, 0.0}, q_up);
    const Vector3 p_ned{position.x, -position.y, -position.z};

    for (std::size_t index = 0; index < link_names_.size(); ++index) {
      const auto & transform = transforms[index].transform;
      const Vector3 local_p{
        transform.translation.x, transform.translation.y, transform.translation.z};
      const Quaternion local_q{
        transform.rotation.x, transform.rotation.y, transform.rotation.z, transform.rotation.w};
      const Vector3 offset = rotate(q_ned, local_p);
      const Quaternion orientation_out = quaternion_product(q_ned, local_q);

      nav_msgs::msg::Odometry message;
      message.header.stamp = current->header.stamp;
      message.header.frame_id = "world_ned";
      message.child_frame_id = prefix_ + link_names_[index];
      message.pose.pose.position.x = p_ned[0] + offset[0];
      message.pose.pose.position.y = p_ned[1] + offset[1];
      message.pose.pose.position.z = p_ned[2] + offset[2];
      message.pose.pose.orientation.x = orientation_out[0];
      message.pose.pose.orientation.y = orientation_out[1];
      message.pose.pose.orientation.z = orientation_out[2];
      message.pose.pose.orientation.w = orientation_out[3];
      // ManualTrajectory never integrates. Zero twist deliberately means pose-only playback.
      pose_pubs_.at(link_names_[index])->publish(message);
    }

    nav_msgs::msg::Odometry root_message;
    root_message.header.stamp = root->header.stamp;
    root_message.header.frame_id = "world_ned";
    root_message.child_frame_id = prefix_ + "base";
    root_message.pose.pose.position.x = p_ned[0];
    root_message.pose.pose.position.y = p_ned[1];
    root_message.pose.pose.position.z = p_ned[2];
    root_message.pose.pose.orientation.x = q_ned[0];
    root_message.pose.pose.orientation.y = q_ned[1];
    root_message.pose.pose.orientation.z = q_ned[2];
    root_message.pose.pose.orientation.w = q_ned[3];
    // The old manager writes WORLD twist. Convert it to standard child/body twist.
    const Quaternion inverse{-q_up[0], -q_up[1], -q_up[2], q_up[3]};
    const Vector3 linear{root->twist.twist.linear.x, root->twist.twist.linear.y,
      root->twist.twist.linear.z};
    const Vector3 angular{root->twist.twist.angular.x, root->twist.twist.angular.y,
      root->twist.twist.angular.z};
    const Vector3 linear_out = rotate(inverse, linear);
    const Vector3 angular_out = rotate(inverse, angular);
    root_message.twist.twist.linear.x = linear_out[0];
    root_message.twist.twist.linear.y = linear_out[1];
    root_message.twist.twist.linear.z = linear_out[2];
    root_message.twist.twist.angular.x = angular_out[0];
    root_message.twist.twist.angular.y = angular_out[1];
    root_message.twist.twist.angular.z = angular_out[2];
    root_pub_->publish(root_message);

    last_published_ = stamp;
    set_status("active");
    return;
  }

  if (last_published_ == stamp_ns(joints_.back().header.stamp)) {
    set_status("active");
  } else {
    set_status("waiting_tf");
  }
}

}  // namespace asr_sdm_amphix_kinematic

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    auto node = std::make_shared<asr_sdm_amphix_kinematic::KinematicBridge>();
    rclcpp::spin(node);
    node.reset();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("asr_sdm_kinematic_bridge"), "%s", error.what());
    exit_code = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return exit_code;
}
