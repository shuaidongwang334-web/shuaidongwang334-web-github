#include "fishbot_rrt_star_planner/rrt_star_planner.hpp"

#include <algorithm>
#include <list>
#include <memory>
#include <string>
#include <utility>

#include "pluginlib/class_list_macros.hpp"

namespace fishbot_rrt_star_planner
{

void RRTStarPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent.lock();
  name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros_->getCostmap();
  global_frame_ = costmap_ros_->getGlobalFrameID();

  declareParameters();
  readParameters();

  RCLCPP_INFO(
    node_->get_logger(),
    "Fishbot RRT* planner configured: goal_tolerance=%.2f radius=%.2f epsilon=%.2f max_nodes=%d min_nodes=%d goal_bias=%.2f",
    goal_tolerance_, radius_, epsilon_, max_num_nodes_, min_num_nodes_, goal_sample_rate_);
}

void RRTStarPlanner::cleanup()
{
  RCLCPP_INFO(node_->get_logger(), "Fishbot RRT* planner cleanup");
}

void RRTStarPlanner::activate()
{
  RCLCPP_INFO(node_->get_logger(), "Fishbot RRT* planner activate");
}

void RRTStarPlanner::deactivate()
{
  RCLCPP_INFO(node_->get_logger(), "Fishbot RRT* planner deactivate");
}

void RRTStarPlanner::declareParameters()
{
  node_->declare_parameter(name_ + ".goal_tolerance", rclcpp::ParameterValue(goal_tolerance_));
  node_->declare_parameter(name_ + ".radius", rclcpp::ParameterValue(radius_));
  node_->declare_parameter(name_ + ".epsilon", rclcpp::ParameterValue(epsilon_));
  node_->declare_parameter(name_ + ".max_num_nodes", rclcpp::ParameterValue(max_num_nodes_));
  node_->declare_parameter(name_ + ".min_num_nodes", rclcpp::ParameterValue(min_num_nodes_));
  node_->declare_parameter(name_ + ".goal_sample_rate", rclcpp::ParameterValue(goal_sample_rate_));
  node_->declare_parameter(name_ + ".obstacle_cost_threshold", rclcpp::ParameterValue(obstacle_cost_threshold_));
  node_->declare_parameter(name_ + ".allow_unknown", rclcpp::ParameterValue(allow_unknown_));
  node_->declare_parameter(name_ + ".sampling_padding", rclcpp::ParameterValue(sampling_padding_));
}

void RRTStarPlanner::readParameters()
{
  node_->get_parameter(name_ + ".goal_tolerance", goal_tolerance_);
  node_->get_parameter(name_ + ".radius", radius_);
  node_->get_parameter(name_ + ".epsilon", epsilon_);
  node_->get_parameter(name_ + ".max_num_nodes", max_num_nodes_);
  node_->get_parameter(name_ + ".min_num_nodes", min_num_nodes_);
  node_->get_parameter(name_ + ".goal_sample_rate", goal_sample_rate_);
  node_->get_parameter(name_ + ".obstacle_cost_threshold", obstacle_cost_threshold_);
  node_->get_parameter(name_ + ".allow_unknown", allow_unknown_);
  node_->get_parameter(name_ + ".sampling_padding", sampling_padding_);

  max_num_nodes_ = std::max(10, max_num_nodes_);
  min_num_nodes_ = std::clamp(min_num_nodes_, 1, max_num_nodes_);
  epsilon_ = std::max(0.02, epsilon_);
  radius_ = std::max(epsilon_, radius_);
  goal_sample_rate_ = std::clamp(goal_sample_rate_, 0.0, 1.0);
  obstacle_cost_threshold_ = std::clamp(obstacle_cost_threshold_, 1, 255);
}

nav_msgs::msg::Path RRTStarPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  RCLCPP_INFO(
    node_->get_logger(),
    "RRT* planning from (%.2f, %.2f) to (%.2f, %.2f)",
    start.pose.position.x, start.pose.position.y, goal.pose.position.x, goal.pose.position.y);

  const std::pair<double, double> start_point{start.pose.position.x, start.pose.position.y};
  const std::pair<double, double> goal_point{goal.pose.position.x, goal.pose.position.y};

  const double min_x = costmap_->getOriginX() + sampling_padding_;
  const double min_y = costmap_->getOriginY() + sampling_padding_;
  const double max_x = costmap_->getOriginX() + costmap_->getSizeInMetersX() - sampling_padding_;
  const double max_y = costmap_->getOriginY() + costmap_->getSizeInMetersY() - sampling_padding_;

  RRTStar planner(
    start_point,
    goal_point,
    costmap_,
    goal_tolerance_,
    radius_,
    epsilon_,
    static_cast<unsigned int>(max_num_nodes_),
    static_cast<unsigned int>(min_num_nodes_),
    min_x,
    max_x,
    min_y,
    max_y,
    goal_sample_rate_,
    static_cast<unsigned char>(obstacle_cost_threshold_),
    allow_unknown_);

  std::list<std::pair<double, double>> raw_path;
  if (!planner.pathPlanning(raw_path)) {
    RCLCPP_WARN(node_->get_logger(), "RRT* failed to find a valid path");
    nav_msgs::msg::Path empty_path;
    empty_path.header.stamp = node_->now();
    empty_path.header.frame_id = global_frame_;
    return empty_path;
  }

  auto path = convertPathToMsg(raw_path);
  RCLCPP_INFO(node_->get_logger(), "RRT* path found, poses=%zu", path.poses.size());
  return path;
}

nav_msgs::msg::Path RRTStarPlanner::convertPathToMsg(
  const std::list<std::pair<double, double>> & raw_path) const
{
  nav_msgs::msg::Path path;
  path.header.stamp = node_->now();
  path.header.frame_id = global_frame_;

  for (const auto & point : raw_path) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = point.first;
    pose.pose.position.y = point.second;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }

  return path;
}

}  // namespace fishbot_rrt_star_planner

PLUGINLIB_EXPORT_CLASS(
  fishbot_rrt_star_planner::RRTStarPlanner,
  nav2_core::GlobalPlanner)
