#include <cmath>
#include <chrono>
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "turtlesim/msg/pose.hpp"

using namespace std::chrono_literals;

namespace
{
// Control loop at 20 Hz, so steering is corrected every 50 ms
constexpr auto kControlPeriod = 50ms;
// Stop within this distance of the target. Must stay below the planner's
// arrival radius (0.2), or the rover could stop before the waypoint counts.
constexpr double kStopDistance = 0.15;
// Turn rate (rad/s) per radian of heading error
constexpr double kHeadingGain = 4.0;
// Above this heading error (about 29 degrees), slow down and turn first
constexpr double kSharpTurnThreshold = 0.5;
// Forward speed per unit of distance, so the rover slows as it arrives
constexpr double kDistanceGain = 1.5;
constexpr double kMaxLinearSpeed = 2.5;
// Small forward speed kept during sharp turns
constexpr double kTurningSpeed = 0.2;
constexpr size_t kQueueDepth = 10;
}  // namespace

class RoverDriver : public rclcpp::Node
{
public:
  RoverDriver() : Node("rover_driver_node")
  {
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/turtle1/cmd_vel", kQueueDepth);

    pose_sub_ = this->create_subscription<turtlesim::msg::Pose>(
      "/turtle1/pose", kQueueDepth, [this](const turtlesim::msg::Pose::SharedPtr msg) {
        pose_ = *msg;
        has_pose_ = true;
      });

    target_sub_ = this->create_subscription<geometry_msgs::msg::Point>(
      "/target_waypoint", kQueueDepth, [this](const geometry_msgs::msg::Point::SharedPtr msg) {
        target_ = *msg;
        has_target_ = true;
      });

    control_timer_ = this->create_wall_timer(kControlPeriod, [this]() {
      if (!has_pose_ || !has_target_) return;

      double dx = target_.x - pose_.x;
      double dy = target_.y - pose_.y;
      double distance = std::hypot(dx, dy);
      double target_angle = std::atan2(dy, dx);

      // Normalize angle error between -pi and +pi
      double angle_error = target_angle - pose_.theta;
      while (angle_error > M_PI) angle_error -= 2.0 * M_PI;
      while (angle_error < -M_PI) angle_error += 2.0 * M_PI;

      auto cmd = geometry_msgs::msg::Twist();
      if (distance > kStopDistance) {
        cmd.angular.z = kHeadingGain * angle_error;
        // Slow down linear speed if turning sharply
        cmd.linear.x = (std::abs(angle_error) < kSharpTurnThreshold) ?
          std::min(kMaxLinearSpeed, kDistanceGain * distance) : kTurningSpeed;
      }
      cmd_pub_->publish(cmd);
    });
  }

private:
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr target_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  turtlesim::msg::Pose pose_;
  geometry_msgs::msg::Point target_;
  bool has_pose_ = false;
  bool has_target_ = false;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RoverDriver>());
  rclcpp::shutdown();
  return 0;
}