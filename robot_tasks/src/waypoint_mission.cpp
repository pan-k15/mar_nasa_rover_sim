/**
 * waypoint_mission.cpp
 *
 * Reads a list of waypoints from a YAML parameter and drives the rover
 * through them sequentially via the RoverNavigator action client.
 */

#include <vector>
#include <string>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using namespace std::chrono_literals;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandle     = rclcpp_action::ClientGoalHandle<NavigateToPose>;

class WaypointMission : public rclcpp::Node
{
public:
  WaypointMission()
  : Node("waypoint_mission"), current_wp_(0), mission_active_(false)
  {
    // Declare waypoints as flat list: [x0, y0, yaw0, x1, y1, yaw1, ...]
    declare_parameter<std::vector<double>>(
      "waypoints",
      {2.0, 0.0, 0.0,
       5.0, 3.0, 1.57,
       0.0, 5.0, 3.14,
       0.0, 0.0, 0.0});  // Return home

    nav_client_ = rclcpp_action::create_client<NavigateToPose>(
      this, "navigate_to_pose");

    // Start mission after a short delay to allow Nav2 to come up
    start_timer_ = create_wall_timer(
      5s, [this]() {
        start_timer_->cancel();
        startMission();
      });

    RCLCPP_INFO(get_logger(), "WaypointMission node ready. Mission starts in 5s.");
  }

private:
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp::TimerBase::SharedPtr start_timer_;

  std::vector<double> waypoints_;
  size_t current_wp_;
  bool   mission_active_;

  geometry_msgs::msg::PoseStamped makeGoal(double x, double y, double yaw)
  {
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.header.stamp    = now();
    goal.pose.position.x = x;
    goal.pose.position.y = y;
    goal.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0, 0, yaw);
    goal.pose.orientation = tf2::toMsg(q);
    return goal;
  }

  void startMission()
  {
    waypoints_ = get_parameter("waypoints").as_double_array();

    if (waypoints_.size() % 3 != 0) {
      RCLCPP_ERROR(get_logger(),
        "Waypoints list must be a multiple of 3 (x, y, yaw). Aborting.");
      return;
    }

    RCLCPP_INFO(get_logger(),
      "Starting mission with %zu waypoints.", waypoints_.size() / 3);

    mission_active_ = true;
    sendNextWaypoint();
  }

  void sendNextWaypoint()
  {
    if (!mission_active_) return;

    if (current_wp_ * 3 >= waypoints_.size()) {
      RCLCPP_INFO(get_logger(), "Mission complete! All waypoints visited.");
      mission_active_ = false;
      return;
    }

    if (!nav_client_->wait_for_action_server(5s)) {
      RCLCPP_ERROR(get_logger(), "Nav2 action server unavailable.");
      return;
    }

    double x   = waypoints_[current_wp_ * 3 + 0];
    double y   = waypoints_[current_wp_ * 3 + 1];
    double yaw = waypoints_[current_wp_ * 3 + 2];

    RCLCPP_INFO(get_logger(),
      "Navigating to WP %zu: (%.2f, %.2f, yaw=%.2f)",
      current_wp_ + 1, x, y, yaw);

    auto goal_msg = NavigateToPose::Goal{};
    goal_msg.pose = makeGoal(x, y, yaw);

    auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions{};
    options.result_callback = [this](const GoalHandle::WrappedResult & result) {
      if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
        RCLCPP_INFO(get_logger(), "WP %zu reached.", current_wp_ + 1);
        ++current_wp_;
        sendNextWaypoint();
      } else {
        RCLCPP_ERROR(get_logger(), "WP %zu failed — code %d. Retrying.",
          current_wp_ + 1, static_cast<int>(result.code));
        // Simple retry — could add max-retry logic here
        sendNextWaypoint();
      }
    };

    nav_client_->async_send_goal(goal_msg, options);
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WaypointMission>());
  rclcpp::shutdown();
  return 0;
}
