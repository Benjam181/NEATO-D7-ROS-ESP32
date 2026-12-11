#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/transform_broadcaster.h>

class WheelOdomNode : public rclcpp::Node
{
public:
  WheelOdomNode()
  : Node("wheel_odom_node"), tf_broadcaster_(*this)
  {
    wheel_radius_ = declare_parameter<double>("wheel_radius", 0.0);
    wheel_separation_ = declare_parameter<double>("wheel_separation", 0.0);
    pulses_per_revolution_ = declare_parameter<double>("pulses_per_revolution", 0.0);
    left_encoder_polarity_ = declare_parameter<int>("left_encoder_polarity", 1);
    right_encoder_polarity_ = declare_parameter<int>("right_encoder_polarity", 1);
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");

    if (wheel_radius_ <= 0.0 || wheel_separation_ <= 0.0 ||
        pulses_per_revolution_ <= 0.0) {
      throw std::invalid_argument(
              "wheel_radius, wheel_separation, and pulses_per_revolution must be calibrated "
              "and greater than zero");
    }
    if (left_encoder_polarity_ != -1 && left_encoder_polarity_ != 1) {
      throw std::invalid_argument("left_encoder_polarity must be -1 or 1");
    }
    if (right_encoder_polarity_ != -1 && right_encoder_polarity_ != 1) {
      throw std::invalid_argument("right_encoder_polarity must be -1 or 1");
    }

    odom_publisher_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    joint_state_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        handle_joint_state(*msg);
      });
    twist_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        handle_twist(*msg);
      });
  }

private:
  static int64_t pulse_delta(uint32_t current, uint32_t previous)
  {
    const uint32_t unsigned_delta = current - previous;
    if (unsigned_delta <= static_cast<uint32_t>(std::numeric_limits<int32_t>::max())) {
      return static_cast<int64_t>(unsigned_delta);
    }
    return static_cast<int64_t>(unsigned_delta) - (int64_t{1} << 32);
  }

  void handle_twist(const geometry_msgs::msg::Twist & twist)
  {
    constexpr double deadband = 0.05;

    // movementNode currently treats rotation as an in-place command, even when
    // linear.x is also set, and otherwise only supports straight-line movement.
    if (std::abs(twist.angular.z) > deadband) {
      left_direction_ = twist.angular.z > 0.0 ? -1 : 1;
      right_direction_ = -left_direction_;
    } else if (std::abs(twist.linear.x) > deadband) {
      left_direction_ = twist.linear.x > 0.0 ? 1 : -1;
      right_direction_ = left_direction_;
    } else {
      left_direction_ = 0;
      right_direction_ = 0;
    }
  }

  void handle_joint_state(const sensor_msgs::msg::JointState & msg)
  {
    const auto left = std::find(msg.name.begin(), msg.name.end(), "left_wheel");
    const auto right = std::find(msg.name.begin(), msg.name.end(), "right_wheel");
    if (left == msg.name.end() || right == msg.name.end()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "JointState must contain left_wheel and right_wheel");
      return;
    }

    const auto left_index = static_cast<size_t>(std::distance(msg.name.begin(), left));
    const auto right_index = static_cast<size_t>(std::distance(msg.name.begin(), right));
    if (left_index >= msg.position.size() || right_index >= msg.position.size()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "JointState position array is missing wheel encoder counts");
      return;
    }

    const double left_position = msg.position[left_index];
    const double right_position = msg.position[right_index];
    constexpr double max_count = static_cast<double>(std::numeric_limits<uint32_t>::max());
    if (!std::isfinite(left_position) || !std::isfinite(right_position) ||
        left_position < 0.0 || right_position < 0.0 ||
        left_position > max_count || right_position > max_count) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "JointState encoder counts must be finite uint32 values");
      return;
    }

    const uint32_t left_count = static_cast<uint32_t>(left_position);
    const uint32_t right_count = static_cast<uint32_t>(right_position);
    const rclcpp::Time stamp(msg.header.stamp);

    if (!has_previous_counts_) {
      previous_left_count_ = left_count;
      previous_right_count_ = right_count;
      previous_stamp_ = stamp;
      has_previous_counts_ = true;
      publish(stamp, 0.0, 0.0);
      return;
    }

    const double dt = (stamp - previous_stamp_).seconds();
    const int64_t left_pulses = pulse_delta(left_count, previous_left_count_);
    const int64_t right_pulses = pulse_delta(right_count, previous_right_count_);
    previous_left_count_ = left_count;
    previous_right_count_ = right_count;
    previous_stamp_ = stamp;

    if (dt <= 0.0) {
      RCLCPP_WARN(get_logger(), "Ignoring encoder sample with non-increasing timestamp");
      return;
    }

    const double meters_per_pulse =
      (2.0 * M_PI * wheel_radius_) / pulses_per_revolution_;
    const double left_distance =
      static_cast<double>(left_pulses) * left_direction_ *
      left_encoder_polarity_ * meters_per_pulse;
    const double right_distance =
      static_cast<double>(right_pulses) * right_direction_ *
      right_encoder_polarity_ * meters_per_pulse;

    const double distance = (left_distance + right_distance) / 2.0;
    const double delta_yaw = (right_distance - left_distance) / wheel_separation_;
    const double midpoint_yaw = yaw_ + delta_yaw / 2.0;
    x_ += distance * std::cos(midpoint_yaw);
    y_ += distance * std::sin(midpoint_yaw);
    yaw_ = std::atan2(std::sin(yaw_ + delta_yaw), std::cos(yaw_ + delta_yaw));

    publish(stamp, distance / dt, delta_yaw / dt);
  }

  void publish(const rclcpp::Time & stamp, double linear_velocity, double angular_velocity)
  {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.position.z = 0.0;
    odom.pose.pose.orientation.z = std::sin(yaw_ / 2.0);
    odom.pose.pose.orientation.w = std::cos(yaw_ / 2.0);
    odom.twist.twist.linear.x = linear_velocity;
    odom.twist.twist.angular.z = angular_velocity;
    odom_publisher_->publish(odom);

    geometry_msgs::msg::TransformStamped transform;
    transform.header = odom.header;
    transform.child_frame_id = base_frame_;
    transform.transform.translation.x = x_;
    transform.transform.translation.y = y_;
    transform.transform.translation.z = 0.0;
    transform.transform.rotation = odom.pose.pose.orientation;
    tf_broadcaster_.sendTransform(transform);
  }

  double wheel_radius_;
  double wheel_separation_;
  double pulses_per_revolution_;
  int left_encoder_polarity_;
  int right_encoder_polarity_;
  std::string odom_frame_;
  std::string base_frame_;

  bool has_previous_counts_ = false;
  uint32_t previous_left_count_ = 0;
  uint32_t previous_right_count_ = 0;
  rclcpp::Time previous_stamp_{0, 0, RCL_ROS_TIME};
  int left_direction_ = 0;
  int right_direction_ = 0;
  double x_ = 0.0;
  double y_ = 0.0;
  double yaw_ = 0.0;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_subscription_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<WheelOdomNode>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(rclcpp::get_logger("wheel_odom_node"), "%s", exception.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
