#include <chrono>
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "turtlesim/msg/pose.hpp"
#include "turtlesim/srv/set_pen.hpp"

using namespace std::chrono_literals;

namespace
{
constexpr auto kWanderPeriod = 100ms;  // 10 Hz
// The turtlesim window is about 11 x 11. These leave a margin of about
// 2 units on each side, giving the turtle room to turn away.
constexpr float kWallMin = 2.0f;
constexpr float kWallMax = 9.0f;
constexpr float kStartPosition = 5.5f;  // middle of the window
// Near a wall: drive slower and turn (turn radius = 1.0 / 2.5 = 0.4 units)
constexpr double kWallLinearSpeed = 1.0;
constexpr double kWallTurnRate = 2.5;
// Open space: drive straight and faster
constexpr double kCruiseSpeed = 2.0;
constexpr uint8_t kPenWidth = 3;
// Red warns that the turtle is near a wall; green means open space
struct PenColor { uint8_t r, g, b; };
constexpr PenColor kNearWallColor{255, 50, 50};
constexpr PenColor kOpenSpaceColor{50, 255, 100};
constexpr size_t kQueueDepth = 10;
}  // namespace

class TurtleMover : public rclcpp::Node
{
public:
  TurtleMover() : Node("turtle_mover_node")
  {
    publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/turtle1/cmd_vel", kQueueDepth);

    // SERVICE CLIENT: Connects to /turtle1/set_pen
    pen_client_ = this->create_client<turtlesim::srv::SetPen>("/turtle1/set_pen");

    subscription_ = this->create_subscription<turtlesim::msg::Pose>(
      "/turtle1/pose", kQueueDepth, [this](const turtlesim::msg::Pose::SharedPtr msg) {
        current_x_ = msg->x;
        current_y_ = msg->y;
      });

    wander_timer_ = this->create_wall_timer(kWanderPeriod, [this]() {
      auto cmd = geometry_msgs::msg::Twist();
      bool near_wall = (current_x_ > kWallMax || current_x_ < kWallMin ||
        current_y_ > kWallMax || current_y_ < kWallMin);

      if (near_wall) {
        cmd.linear.x = kWallLinearSpeed;
        cmd.angular.z = kWallTurnRate;
        if (!is_red_) {
          // Only flips if the request was sent
          is_red_ = set_pen_color(kNearWallColor.r, kNearWallColor.g, kNearWallColor.b);
        }
      } else {
        cmd.linear.x = kCruiseSpeed;
        cmd.angular.z = 0.0;  // no turning
        if (is_red_) {
          // Retries if the service isn't ready
          is_red_ = !set_pen_color(kOpenSpaceColor.r, kOpenSpaceColor.g, kOpenSpaceColor.b);
        }
      }
      publisher_->publish(cmd);
    });
  }

private:
  bool set_pen_color(uint8_t r, uint8_t g, uint8_t b)
  {
    if (!pen_client_->service_is_ready()) return false;
    auto request = std::make_shared<turtlesim::srv::SetPen::Request>();
    request->r = r;
    request->g = g;
    request->b = b;
    request->width = kPenWidth;
    request->off = 0;
    pen_client_->async_send_request(request); // Non-blocking service call
    return true;
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr subscription_;
  rclcpp::Client<turtlesim::srv::SetPen>::SharedPtr pen_client_;
  rclcpp::TimerBase::SharedPtr wander_timer_;
  float current_x_ = kStartPosition;
  float current_y_ = kStartPosition;
  bool is_red_ = false;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TurtleMover>());
  rclcpp::shutdown();
  return 0;
}