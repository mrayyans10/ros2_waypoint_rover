#include <vector>   // For std::vector (dynamic array holding our list of waypoints)
#include <utility>  // For std::pair (groups an X and Y coordinate together)
#include <cmath>    // For std::hypot (calculates straight-line Euclidean distance)
#include <chrono>   // For time literals like 200ms
#include <memory>   // For std::make_shared (smart pointers used by ROS2)

#include "rclcpp/rclcpp.hpp"               // Core ROS2 C++ client library
#include "geometry_msgs/msg/point.hpp"     // Message type containing x, y, z coordinates
#include "turtlesim/msg/pose.hpp"          // Message type containing turtle's x, y, theta
#include "std_srvs/srv/empty.hpp"          // Service type with no request/response data (used by /clear)

using namespace std::chrono_literals;

class MissionPlanner : public rclcpp::Node
{
public:
  // Constructor: Initializes the node with the name "mission_planner_node"
  MissionPlanner() : Node("mission_planner_node")
  {
    // 1. Define the 4 corners of our square patrol route as {X, Y} pairs
    waypoints_ = {{2.5, 2.5}, {8.5, 2.5}, {8.5, 8.5}, {2.5, 8.5}};

    // 2. PUBLISHER (TODO 1):
    // Creates a publisher that broadcasts Point messages on "/target_waypoint".
    // '10' is the queue size (how many messages to buffer if the subscriber is slow).
    target_pub_ = this->create_publisher<geometry_msgs::msg::Point>("/target_waypoint", 10);

    // 3. SERVICE CLIENT (TODO 2):
    // Connects to turtlesim's built-in "/clear" service to wipe pen trails off the screen.
    clear_client_ = this->create_client<std_srvs::srv::Empty>("/clear");

    // 4. SUBSCRIBER:
    // Listens to "/turtle1/pose". Every time turtlesim publishes the turtle's position,
    // this lambda function runs automatically.
    pose_sub_ = this->create_subscription<turtlesim::msg::Pose>(
      "/turtle1/pose", 10, [this](const turtlesim::msg::Pose::SharedPtr msg) {
        
        // Calculate distance from current position (msg->x, msg->y) to current target waypoint
        double dx = waypoints_[idx_].first - msg->x;
        double dy = waypoints_[idx_].second - msg->y;
        double dist = std::hypot(dx, dy);

        // Check if we arrived within 0.2 units of the target corner
        if (dist < 0.2) {
          // Advance to the next waypoint index.
          // The modulo operator (%) wraps 4 back to 0 so it loops forever: 0 -> 1 -> 2 -> 3 -> 0
          idx_ = (idx_ + 1) % waypoints_.size();

          RCLCPP_INFO(this->get_logger(), "Reached waypoint! Moving to (%0.1f, %0.1f)",
                      waypoints_[idx_].first, waypoints_[idx_].second);

          // 5. CALL SERVICE ON LAP COMPLETION (TODO 3):
          // If idx_ wrapped back to 0, we just finished all 4 corners (one full lap).
          if (idx_ == 0) {
            // Always verify the service server is awake before sending a request
            if (clear_client_->service_is_ready()) {
              // Empty service requests still require creating an empty Request object
              auto request = std::make_shared<std_srvs::srv::Empty::Request>();
              
              // Send the request asynchronously so we don't freeze the node while waiting
              clear_client_->async_send_request(request);
              RCLCPP_INFO(this->get_logger(), "Lap complete! Cleared the screen.");
            }
          }
        }
      });

    // 6. TIMER:
    // Runs every 200 milliseconds (5 times per second) to continuously tell
    // rover_driver where the current target waypoint is.
    timer_ = this->create_wall_timer(200ms, [this]() {
      // Create a blank Point message and fill in the active waypoint's X and Y
      auto pt = geometry_msgs::msg::Point();
      pt.x = waypoints_[idx_].first;
      pt.y = waypoints_[idx_].second;
      pt.z = 0.0; // Turtlesim is 2D, so Z stays 0

      // 7. PUBLISH TARGET (TODO 4):
      target_pub_->publish(pt);
    });
  }

private:
  // Member variables (ending with '_' is standard ROS2 C++ style to distinguish class fields)
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr target_pub_;
  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub_;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr clear_client_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::vector<std::pair<double, double>> waypoints_;
  size_t idx_ = 0; // Tracks which corner (0, 1, 2, or 3) the rover is currently heading toward
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);                         // Initialize ROS2 communications
  rclcpp::spin(std::make_shared<MissionPlanner>()); // Keep the node alive and processing callbacks
  rclcpp::shutdown();                               // Clean up resources on Ctrl+C
  return 0;
}