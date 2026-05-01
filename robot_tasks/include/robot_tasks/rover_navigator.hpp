#pragma once
#ifndef ROBOT_TASKS__ROVER_NAVIGATOR_HPP_
#define ROBOT_TASKS__ROVER_NAVIGATOR_HPP_

#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"

namespace robot_tasks
{

/**
 * @brief RoverNavigator — sends NavigateToPose goals to Nav2 and publishes
 *        emergency stop commands when obstacles are detected by the vision stack.
 */
class RoverNavigator : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav  = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  explicit RoverNavigator(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /** Send a single navigation goal. Returns false if server unavailable. */
  bool navigateTo(const geometry_msgs::msg::PoseStamped & goal);

  /** Cancel the active navigation goal. */
  void cancelNavigation();

private:
  // ── Action client ────────────────────────────────────────────────────────
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;

  // ── Subscriptions ────────────────────────────────────────────────────────
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr obstacle_sub_;

  // ── Publishers ───────────────────────────────────────────────────────────
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;

  // ── TF2 ─────────────────────────────────────────────────────────────────
  std::shared_ptr<tf2_ros::Buffer>             tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener>  tf_listener_;

  // ── State ────────────────────────────────────────────────────────────────
  nav_msgs::msg::Odometry::SharedPtr current_odom_;
  bool obstacle_detected_{false};
  GoalHandleNav::SharedPtr active_goal_handle_;

  // ── Callbacks ────────────────────────────────────────────────────────────
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void obstacleCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);

  void goalResponseCallback(GoalHandleNav::SharedPtr goal_handle);
  void feedbackCallback(
    GoalHandleNav::SharedPtr,
    const std::shared_ptr<const NavigateToPose::Feedback> feedback);
  void resultCallback(const GoalHandleNav::WrappedResult & result);

  void emergencyStop();
};

}  // namespace robot_tasks

#endif  // ROBOT_TASKS__ROVER_NAVIGATOR_HPP_
