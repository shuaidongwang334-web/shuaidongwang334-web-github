#include "fishbot_rrt_planner/rrt_global_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"

namespace fishbot_rrt_planner
{

RRTGlobalPlanner::RRTGlobalPlanner()
: rng_(std::random_device{}())
{
}

void RRTGlobalPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent.lock();
  if (!node_) {
    throw std::runtime_error("RRTGlobalPlanner: lifecycle node expired");
  }

  name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros_->getCostmap();
  logger_ = node_->get_logger();
  clock_ = node_->get_clock();

  auto declare_if_not = [this](const std::string & param_name, const rclcpp::ParameterValue & value) {
    if (!node_->has_parameter(param_name)) {
      node_->declare_parameter(param_name, value);
    }
  };

  declare_if_not(name_ + ".max_iterations", rclcpp::ParameterValue(max_iterations_));
  declare_if_not(name_ + ".step_size", rclcpp::ParameterValue(step_size_));
  declare_if_not(name_ + ".goal_tolerance", rclcpp::ParameterValue(goal_tolerance_));
  declare_if_not(name_ + ".goal_bias", rclcpp::ParameterValue(goal_bias_));
  declare_if_not(name_ + ".collision_check_resolution", rclcpp::ParameterValue(collision_check_resolution_));
  declare_if_not(name_ + ".lethal_cost_threshold", rclcpp::ParameterValue(lethal_cost_threshold_));
  declare_if_not(name_ + ".allow_unknown", rclcpp::ParameterValue(allow_unknown_));
  declare_if_not(name_ + ".smooth_path", rclcpp::ParameterValue(smooth_path_));
  declare_if_not(name_ + ".use_terrain_grid", rclcpp::ParameterValue(use_terrain_grid_));
  declare_if_not(name_ + ".terrain_grid_topic", rclcpp::ParameterValue(terrain_grid_topic_));
  declare_if_not(name_ + ".terrain_lethal_threshold", rclcpp::ParameterValue(terrain_lethal_threshold_));

  node_->get_parameter(name_ + ".max_iterations", max_iterations_);
  node_->get_parameter(name_ + ".step_size", step_size_);
  node_->get_parameter(name_ + ".goal_tolerance", goal_tolerance_);
  node_->get_parameter(name_ + ".goal_bias", goal_bias_);
  node_->get_parameter(name_ + ".collision_check_resolution", collision_check_resolution_);
  node_->get_parameter(name_ + ".lethal_cost_threshold", lethal_cost_threshold_);
  node_->get_parameter(name_ + ".allow_unknown", allow_unknown_);
  node_->get_parameter(name_ + ".smooth_path", smooth_path_);
  node_->get_parameter(name_ + ".use_terrain_grid", use_terrain_grid_);
  node_->get_parameter(name_ + ".terrain_grid_topic", terrain_grid_topic_);
  node_->get_parameter(name_ + ".terrain_lethal_threshold", terrain_lethal_threshold_);

  if (use_terrain_grid_) {
    terrain_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      terrain_grid_topic_, rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&RRTGlobalPlanner::terrainCallback, this, std::placeholders::_1));
  }

  RCLCPP_INFO(logger_, "Configured %s: max_iter=%d step=%.2f goal_bias=%.2f",
    name_.c_str(), max_iterations_, step_size_, goal_bias_);
}

void RRTGlobalPlanner::cleanup()
{
  terrain_sub_.reset();
  terrain_grid_.reset();
  RCLCPP_INFO(logger_, "Cleaned up RRTGlobalPlanner");
}

void RRTGlobalPlanner::activate()
{
  RCLCPP_INFO(logger_, "Activated RRTGlobalPlanner");
}

void RRTGlobalPlanner::deactivate()
{
  RCLCPP_INFO(logger_, "Deactivated RRTGlobalPlanner");
}

nav_msgs::msg::Path RRTGlobalPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  nav_msgs::msg::Path empty;
  empty.header.stamp = clock_->now();
  empty.header.frame_id = costmap_ros_->getGlobalFrameID();

  if (start.header.frame_id != empty.header.frame_id || goal.header.frame_id != empty.header.frame_id) {
    RCLCPP_WARN(logger_, "Start/goal frame should be %s. start=%s goal=%s",
      empty.header.frame_id.c_str(), start.header.frame_id.c_str(), goal.header.frame_id.c_str());
  }

  if (!isStateValid(start.pose.position.x, start.pose.position.y)) {
    throw std::runtime_error("RRT start pose is occupied or outside costmap");
  }
  if (!isStateValid(goal.pose.position.x, goal.pose.position.y)) {
    throw std::runtime_error("RRT goal pose is occupied or outside costmap");
  }

  std::vector<Node2D> tree;
  tree.reserve(static_cast<size_t>(max_iterations_));
  tree.push_back({start.pose.position.x, start.pose.position.y, -1});

  Node2D goal_node{goal.pose.position.x, goal.pose.position.y, -1};

  for (int i = 0; i < max_iterations_; ++i) {
    Node2D sample = sampleFree(goal);
    int nearest_id = nearest(tree, sample);
    Node2D new_node = steer(tree[nearest_id], sample);

    if (!isSegmentValid(tree[nearest_id], new_node)) {
      continue;
    }

    new_node.parent = nearest_id;
    tree.push_back(new_node);
    int new_index = static_cast<int>(tree.size()) - 1;

    if (distance(new_node, goal_node) <= goal_tolerance_) {
      if (isSegmentValid(new_node, goal_node)) {
        Node2D final_node = goal_node;
        final_node.parent = new_index;
        tree.push_back(final_node);
        auto path = buildPath(tree, static_cast<int>(tree.size()) - 1, start, goal);
        if (smooth_path_) {
          smoothPath(path);
        }
        RCLCPP_INFO(logger_, "RRT found path with %zu poses after %d iterations", path.poses.size(), i + 1);
        return path;
      }
    }
  }

  throw std::runtime_error("RRT failed to find a valid path");
}

double RRTGlobalPlanner::distance(const Node2D & a, const Node2D & b) const
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

int RRTGlobalPlanner::nearest(const std::vector<Node2D> & tree, const Node2D & sample) const
{
  int best = 0;
  double best_dist = std::numeric_limits<double>::max();
  for (size_t i = 0; i < tree.size(); ++i) {
    const double d = distance(tree[i], sample);
    if (d < best_dist) {
      best_dist = d;
      best = static_cast<int>(i);
    }
  }
  return best;
}

RRTGlobalPlanner::Node2D RRTGlobalPlanner::steer(const Node2D & from, const Node2D & to) const
{
  const double d = distance(from, to);
  if (d <= step_size_) {
    return {to.x, to.y, -1};
  }
  const double ratio = step_size_ / d;
  return {from.x + (to.x - from.x) * ratio, from.y + (to.y - from.y) * ratio, -1};
}

RRTGlobalPlanner::Node2D RRTGlobalPlanner::sampleFree(const geometry_msgs::msg::PoseStamped & goal)
{
  std::uniform_real_distribution<double> p01(0.0, 1.0);
  if (p01(rng_) < goal_bias_) {
    return {goal.pose.position.x, goal.pose.position.y, -1};
  }

  const double origin_x = costmap_->getOriginX();
  const double origin_y = costmap_->getOriginY();
  const double size_x = costmap_->getSizeInMetersX();
  const double size_y = costmap_->getSizeInMetersY();

  std::uniform_real_distribution<double> rx(origin_x, origin_x + size_x);
  std::uniform_real_distribution<double> ry(origin_y, origin_y + size_y);

  for (int i = 0; i < 100; ++i) {
    const double x = rx(rng_);
    const double y = ry(rng_);
    if (isStateValid(x, y)) {
      return {x, y, -1};
    }
  }
  return {rx(rng_), ry(rng_), -1};
}

bool RRTGlobalPlanner::isStateValid(double wx, double wy) const
{
  unsigned int mx = 0;
  unsigned int my = 0;
  if (!costmap_->worldToMap(wx, wy, mx, my)) {
    return false;
  }

  const unsigned char cost = costmap_->getCost(mx, my);
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return allow_unknown_;
  }
  if (static_cast<double>(cost) >= lethal_cost_threshold_) {
    return false;
  }

  if (use_terrain_grid_ && terrainCost(wx, wy) >= terrain_lethal_threshold_) {
    return false;
  }

  return true;
}

bool RRTGlobalPlanner::isSegmentValid(const Node2D & from, const Node2D & to) const
{
  const double d = distance(from, to);
  const int steps = std::max(1, static_cast<int>(std::ceil(d / collision_check_resolution_)));
  for (int i = 0; i <= steps; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(steps);
    const double x = from.x + (to.x - from.x) * t;
    const double y = from.y + (to.y - from.y) * t;
    if (!isStateValid(x, y)) {
      return false;
    }
  }
  return true;
}

nav_msgs::msg::Path RRTGlobalPlanner::buildPath(
  const std::vector<Node2D> & tree,
  int last_index,
  const geometry_msgs::msg::PoseStamped & /*start*/,
  const geometry_msgs::msg::PoseStamped & goal) const
{
  nav_msgs::msg::Path path;
  path.header.stamp = clock_->now();
  path.header.frame_id = costmap_ros_->getGlobalFrameID();

  std::vector<Node2D> reversed;
  int idx = last_index;
  while (idx >= 0) {
    reversed.push_back(tree[static_cast<size_t>(idx)]);
    idx = tree[static_cast<size_t>(idx)].parent;
  }
  std::reverse(reversed.begin(), reversed.end());

  for (size_t i = 0; i < reversed.size(); ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = reversed[i].x;
    pose.pose.position.y = reversed[i].y;
    pose.pose.position.z = 0.0;

    double yaw = 0.0;
    if (i + 1 < reversed.size()) {
      yaw = std::atan2(reversed[i + 1].y - reversed[i].y, reversed[i + 1].x - reversed[i].x);
    } else {
      yaw = tf2::getYaw(goal.pose.orientation);
    }
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    pose.pose.orientation.x = q.x();
    pose.pose.orientation.y = q.y();
    pose.pose.orientation.z = q.z();
    pose.pose.orientation.w = q.w();
    path.poses.push_back(pose);
  }

  return path;
}

void RRTGlobalPlanner::smoothPath(nav_msgs::msg::Path & path) const
{
  if (path.poses.size() < 3) {
    return;
  }

  bool changed = true;
  while (changed) {
    changed = false;
    for (size_t i = 0; i + 2 < path.poses.size();) {
      Node2D a{path.poses[i].pose.position.x, path.poses[i].pose.position.y, -1};
      Node2D b{path.poses[i + 2].pose.position.x, path.poses[i + 2].pose.position.y, -1};
      if (isSegmentValid(a, b)) {
        path.poses.erase(path.poses.begin() + static_cast<long>(i + 1));
        changed = true;
      } else {
        ++i;
      }
    }
  }

  for (size_t i = 0; i < path.poses.size(); ++i) {
    double yaw = 0.0;
    if (i + 1 < path.poses.size()) {
      yaw = std::atan2(
        path.poses[i + 1].pose.position.y - path.poses[i].pose.position.y,
        path.poses[i + 1].pose.position.x - path.poses[i].pose.position.x);
    } else if (i > 0) {
      yaw = std::atan2(
        path.poses[i].pose.position.y - path.poses[i - 1].pose.position.y,
        path.poses[i].pose.position.x - path.poses[i - 1].pose.position.x);
    }
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    path.poses[i].pose.orientation.x = q.x();
    path.poses[i].pose.orientation.y = q.y();
    path.poses[i].pose.orientation.z = q.z();
    path.poses[i].pose.orientation.w = q.w();
  }
}

void RRTGlobalPlanner::terrainCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  terrain_grid_ = msg;
}

int RRTGlobalPlanner::terrainCost(double wx, double wy) const
{
  if (!terrain_grid_) {
    return 0;
  }
  const auto & info = terrain_grid_->info;
  const double origin_x = info.origin.position.x;
  const double origin_y = info.origin.position.y;
  const int mx = static_cast<int>(std::floor((wx - origin_x) / info.resolution));
  const int my = static_cast<int>(std::floor((wy - origin_y) / info.resolution));
  if (mx < 0 || my < 0 || mx >= static_cast<int>(info.width) || my >= static_cast<int>(info.height)) {
    return 0;
  }
  const size_t idx = static_cast<size_t>(my) * info.width + static_cast<size_t>(mx);
  if (idx >= terrain_grid_->data.size()) {
    return 0;
  }
  return terrain_grid_->data[idx] < 0 ? 0 : terrain_grid_->data[idx];
}

}  // namespace fishbot_rrt_planner

PLUGINLIB_EXPORT_CLASS(fishbot_rrt_planner::RRTGlobalPlanner, nav2_core::GlobalPlanner)
