#include "robot_tasks/rover_navigator.hpp"

#include <chrono>
#include <functional>

using namespace std::chrono_literals;
using std::placeholders::_1;
using std::placeholders::_2;

namespace robot_tasks
{

RoverNavigator::RoverNavigator(const rclcpp::NodeOptions & options)
: Node("rover_navigator", options)
{
  // ── Parameters ────────────────────────────────────────────────────────────
  declare_parameter<std::string>("map_frame",  "map");
  declare_parameter<std::string>("base_frame", "base_footprint");
  declare_parameter<double>("goal_timeout_s",  60.0);

  // ── TF2 ─────────────────────────────────────────────────────────────────
  tf_buffer_   = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // ── Nav2 action client ────────────────────────────────────────────────────
  nav_client_ = rclcpp_action::create_client<NavigateToPose>(
    this, "navigate_to_pose");

  // ── Subscriptions ────────────────────────────────────────────────────────
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odom", 10,
    std::bind(&RoverNavigator::odomCallback, this, _1));

  obstacle_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    "/vision/obstacle_pose", 10,
    std::bind(&RoverNavigator::obstacleCallback, this, _1));

  // ── Publishers ───────────────────────────────────────────────────────────
  cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

  RCLCPP_INFO(get_logger(), "RoverNavigator initialised. Waiting for Nav2...");
}

bool RoverNavigator::navigateTo(const geometry_msgs::msg::PoseStamped & goal)
{
  if (!nav_client_->wait_for_action_server(5s)) {
    RCLCPP_ERROR(get_logger(), "NavigateToPose action server not available!");
    return false;
  }

  auto send_goal = NavigateToPose::Goal();
  send_goal.pose = goal;

  auto send_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
  send_options.goal_response_callback =
    std::bind(&RoverNavigator::goalResponseCallback, this, _1);
  send_options.feedback_callback =
    std::bind(&RoverNavigator::feedbackCallback, this, _1, _2);
  send_options.result_callback =
    std::bind(&RoverNavigator::resultCallback, this, _1);

  RCLCPP_INFO(get_logger(), "Sending navigation goal: (%.2f, %.2f)",
    goal.pose.position.x, goal.pose.position.y);

  nav_client_->async_send_goal(send_goal, send_options);
  return true;
}

void RoverNavigator::cancelNavigation()
{
  if (active_goal_handle_) {
    RCLCPP_WARN(get_logger(), "Cancelling active navigation goal.");
    nav_client_->async_cancel_goal(active_goal_handle_);
  }
}

// ── Private callbacks ──────────────────────────────────────────────────────

void RoverNavigator::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  current_odom_ = msg;
}

void RoverNavigator::obstacleCallback(
  const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  RCLCPP_WARN(get_logger(),
    "Obstacle detected at (%.2f, %.2f) — stopping!",
    msg->pose.position.x, msg->pose.position.y);

  obstacle_detected_ = true;
  cancelNavigation();
  emergencyStop();
}

void RoverNavigator::goalResponseCallback(GoalHandleNav::SharedPtr goal_handle)
{
  if (!goal_handle) {
    RCLCPP_ERROR(get_logger(), "Goal rejected by Nav2.");
    return;
  }
  active_goal_handle_ = goal_handle;
  RCLCPP_INFO(get_logger(), "Goal accepted by Nav2.");
}

void RoverNavigator::feedbackCallback(
  GoalHandleNav::SharedPtr,
  const std::shared_ptr<const NavigateToPose::Feedback> feedback)
{
  RCLCPP_DEBUG(get_logger(),
    "Distance remaining: %.2f m",
    feedback->distance_remaining);
}

void RoverNavigator::resultCallback(const GoalHandleNav::WrappedResult & result)
{
  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_INFO(get_logger(), "Goal reached successfully.");
      break;
    case rclcpp_action::ResultCode::ABORTED:
      RCLCPP_ERROR(get_logger(), "Goal aborted by Nav2.");
      break;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_WARN(get_logger(), "Goal cancelled.");
      break;
    default:
      RCLCPP_ERROR(get_logger(), "Unknown result code.");
      break;
  }
  active_goal_handle_.reset();
  obstacle_detected_ = false;
}

void RoverNavigator::emergencyStop()
{
  auto stop_cmd = geometry_msgs::msg::Twist{};  // all zeros = full stop
  for (int i = 0; i < 5; ++i) {
    cmd_vel_pub_->publish(stop_cmd);
    rclcpp::sleep_for(50ms);
  }
}

}  // namespace robot_tasks

// ── main ──────────────────────────────────────────────────────────────────────
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robot_tasks::RoverNavigator>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
