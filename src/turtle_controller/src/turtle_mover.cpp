#include <chrono>
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "turtlesim/msg/pose.hpp"
#include "turtlesim/srv/set_pen.hpp"

using namespace std::chrono_literals;

class TurtleMover : public rclcpp::Node
{
public:
  TurtleMover() : Node("turtle_mover_node")
  {
    publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/turtle1/cmd_vel", 10);

    // SERVICE CLIENT: Connects to /turtle1/set_pen
    pen_client_ = this->create_client<turtlesim::srv::SetPen>("/turtle1/set_pen");

    subscription_ = this->create_subscription<turtlesim::msg::Pose>(
      "/turtle1/pose", 10, [this](const turtlesim::msg::Pose::SharedPtr msg) {
        current_x_ = msg->x;
        current_y_ = msg->y;
      });

    timer_ = this->create_wall_timer(100ms, [this]() {
      auto cmd = geometry_msgs::msg::Twist();
      bool near_wall = (current_x_ > 9.0 || current_x_ < 2.0 || current_y_ > 9.0 || current_y_ < 2.0);

      if (near_wall) {
        cmd.linear.x = 1.0;
        cmd.angular.z = 2.5;
        if (!is_red_) {
          set_pen_color(255, 50, 50); // Red trail near walls
          is_red_ = true;
        }
      } else {
        cmd.linear.x = 2.0;
        cmd.angular.z = 0.0;
        if (is_red_) {
          set_pen_color(50, 255, 100); // Green trail in open space
          is_red_ = false;
        }
      }
      publisher_->publish(cmd);
    });
  }

private:
  void set_pen_color(uint8_t r, uint8_t g, uint8_t b)
  {
    if (!pen_client_->service_is_ready()) return;
    auto request = std::make_shared<turtlesim::srv::SetPen::Request>();
    request->r = r;
    request->g = g;
    request->b = b;
    request->width = 3;
    request->off = 0;
    pen_client_->async_send_request(request); // Non-blocking service call
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr subscription_;
  rclcpp::Client<turtlesim::srv::SetPen>::SharedPtr pen_client_;
  rclcpp::TimerBase::SharedPtr timer_;
  float current_x_ = 5.5;
  float current_y_ = 5.5;
  bool is_red_ = false;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TurtleMover>());
  rclcpp::shutdown();
  return 0;
}