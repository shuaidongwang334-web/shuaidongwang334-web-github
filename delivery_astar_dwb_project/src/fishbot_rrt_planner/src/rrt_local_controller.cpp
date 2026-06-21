#include "fishbot_rrt_planner/rrt_local_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "angles/angles.h"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"

namespace fishbot_rrt_planner
{

RRTLocalController::RRTLocalController()
: rng_(std::random_device{}())
{
}

void RRTLocalController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent.lock();
  if (!node_) {
    throw std::runtime_error("RRTLocalController: lifecycle node expired");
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
  declare_if_not(name_ + ".local_goal_tolerance", rclcpp::ParameterValue(local_goal_tolerance_));
  declare_if_not(name_ + ".lookahead_dist", rclcpp::ParameterValue(lookahead_dist_));
  declare_if_not(name_ + ".rollout_time", rclcpp::ParameterValue(rollout_time_));
  declare_if_not(name_ + ".integration_dt", rclcpp::ParameterValue(integration_dt_));
  declare_if_not(name_ + ".max_vel_x", rclcpp::ParameterValue(max_vel_x_));
  declare_if_not(name_ + ".min_vel_x", rclcpp::ParameterValue(min_vel_x_));
  declare_if_not(name_ + ".max_vel_theta", rclcpp::ParameterValue(max_vel_theta_));
  declare_if_not(name_ + ".goal_bias", rclcpp::ParameterValue(goal_bias_));
  declare_if_not(name_ + ".collision_check_resolution", rclcpp::ParameterValue(collision_check_resolution_));
  declare_if_not(name_ + ".lethal_cost_threshold", rclcpp::ParameterValue(lethal_cost_threshold_));
  declare_if_not(name_ + ".k_yaw", rclcpp::ParameterValue(k_yaw_));
  declare_if_not(name_ + ".min_turning_linear_speed", rclcpp::ParameterValue(min_turning_linear_speed_));
  declare_if_not(name_ + ".use_terrain_grid", rclcpp::ParameterValue(use_terrain_grid_));
  declare_if_not(name_ + ".terrain_grid_topic", rclcpp::ParameterValue(terrain_grid_topic_));
  declare_if_not(name_ + ".terrain_lethal_threshold", rclcpp::ParameterValue(terrain_lethal_threshold_));

  node_->get_parameter(name_ + ".max_iterations", max_iterations_);
  node_->get_parameter(name_ + ".local_goal_tolerance", local_goal_tolerance_);
  node_->get_parameter(name_ + ".lookahead_dist", lookahead_dist_);
  node_->get_parameter(name_ + ".rollout_time", rollout_time_);
  node_->get_parameter(name_ + ".integration_dt", integration_dt_);
  node_->get_parameter(name_ + ".max_vel_x", max_vel_x_);
  node_->get_parameter(name_ + ".min_vel_x", min_vel_x_);
  node_->get_parameter(name_ + ".max_vel_theta", max_vel_theta_);
  min_vel_theta_ = -max_vel_theta_;
  node_->get_parameter(name_ + ".goal_bias", goal_bias_);
  node_->get_parameter(name_ + ".collision_check_resolution", collision_check_resolution_);
  node_->get_parameter(name_ + ".lethal_cost_threshold", lethal_cost_threshold_);
  node_->get_parameter(name_ + ".k_yaw", k_yaw_);
  node_->get_parameter(name_ + ".min_turning_linear_speed", min_turning_linear_speed_);
  node_->get_parameter(name_ + ".use_terrain_grid", use_terrain_grid_);
  node_->get_parameter(name_ + ".terrain_grid_topic", terrain_grid_topic_);
  node_->get_parameter(name_ + ".terrain_lethal_threshold", terrain_lethal_threshold_);

  if (use_terrain_grid_) {
    terrain_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      terrain_grid_topic_, rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&RRTLocalController::terrainCallback, this, std::placeholders::_1));
  }

  RCLCPP_INFO(logger_, "Configured %s: local RRT iter=%d, lookahead=%.2f", name_.c_str(), max_iterations_, lookahead_dist_);
}

void RRTLocalController::cleanup()
{
  terrain_sub_.reset();
  terrain_grid_.reset();
  global_plan_.poses.clear();
  RCLCPP_INFO(logger_, "Cleaned up RRTLocalController");
}

void RRTLocalController::activate()
{
  RCLCPP_INFO(logger_, "Activated RRTLocalController");
}

void RRTLocalController::deactivate()
{
  RCLCPP_INFO(logger_, "Deactivated RRTLocalController");
}

void RRTLocalController::setPlan(const nav_msgs::msg::Path & path)
{
  global_plan_ = path;
}

void RRTLocalController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  current_speed_limit_ = speed_limit;
  speed_limit_is_percentage_ = percentage;
}

geometry_msgs::msg::TwistStamped RRTLocalController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & /*velocity*/,
  nav2_core::GoalChecker * /*goal_checker*/)
{
  if (global_plan_.poses.empty()) {
    throw std::runtime_error("RRTLocalController: global plan is empty");
  }

  const auto local_goal_pose = getLookaheadPoint(pose);
  const State start{pose.pose.position.x, pose.pose.position.y, tf2::getYaw(pose.pose.orientation), -1};
  const State goal{local_goal_pose.pose.position.x, local_goal_pose.pose.position.y, tf2::getYaw(local_goal_pose.pose.orientation), -1};

  auto local_path = runLocalRRT(start, goal);
  if (local_path.size() < 2) {
    throw std::runtime_error("RRTLocalController failed to find local path");
  }

  return trackPath(pose, local_path);
}

geometry_msgs::msg::PoseStamped RRTLocalController::getLookaheadPoint(const geometry_msgs::msg::PoseStamped & pose) const
{
  geometry_msgs::msg::PoseStamped best = global_plan_.poses.back();
  double accumulated = 0.0;
  size_t closest_index = 0;
  double closest_dist = std::numeric_limits<double>::max();

  for (size_t i = 0; i < global_plan_.poses.size(); ++i) {
    const double d = distance(
      pose.pose.position.x, pose.pose.position.y,
      global_plan_.poses[i].pose.position.x, global_plan_.poses[i].pose.position.y);
    if (d < closest_dist) {
      closest_dist = d;
      closest_index = i;
    }
  }

  for (size_t i = closest_index; i + 1 < global_plan_.poses.size(); ++i) {
    accumulated += distance(
      global_plan_.poses[i].pose.position.x, global_plan_.poses[i].pose.position.y,
      global_plan_.poses[i + 1].pose.position.x, global_plan_.poses[i + 1].pose.position.y);
    if (accumulated >= lookahead_dist_) {
      return global_plan_.poses[i + 1];
    }
  }
  return best;
}

std::vector<RRTLocalController::State> RRTLocalController::runLocalRRT(const State & start, const State & goal)
{
  std::vector<State> tree;
  tree.reserve(static_cast<size_t>(max_iterations_));
  tree.push_back(start);

  std::uniform_real_distribution<double> p01(0.0, 1.0);
  std::uniform_real_distribution<double> rx(start.x - lookahead_dist_ * 1.8, start.x + lookahead_dist_ * 1.8);
  std::uniform_real_distribution<double> ry(start.y - lookahead_dist_ * 1.8, start.y + lookahead_dist_ * 1.8);
  std::uniform_real_distribution<double> rv(min_vel_x_, max_vel_x_);
  std::uniform_real_distribution<double> rw(min_vel_theta_, max_vel_theta_);

  for (int i = 0; i < max_iterations_; ++i) {
    State sample;
    if (p01(rng_) < goal_bias_) {
      sample = goal;
    } else {
      sample = {rx(rng_), ry(rng_), 0.0, -1};
    }

    int nearest_id = nearest(tree, sample);
    const double desired_yaw = std::atan2(sample.y - tree[nearest_id].y, sample.x - tree[nearest_id].x);
    double yaw_error = angles::shortest_angular_distance(tree[nearest_id].yaw, desired_yaw);
    double w = std::clamp(k_yaw_ * yaw_error, min_vel_theta_, max_vel_theta_);
    if (p01(rng_) < 0.35) {
      w = rw(rng_);
    }
    double v = rv(rng_);
    if (std::abs(w) > 0.7 * max_vel_theta_) {
      v = std::min(v, min_turning_linear_speed_);
    }

    State new_state = propagate(tree[nearest_id], v, w, rollout_time_);
    if (!isSegmentValid(tree[nearest_id], new_state)) {
      continue;
    }

    new_state.parent = nearest_id;
    tree.push_back(new_state);
    const int new_index = static_cast<int>(tree.size()) - 1;

    if (distance(new_state.x, new_state.y, goal.x, goal.y) <= local_goal_tolerance_) {
      State final_state = goal;
      final_state.parent = new_index;
      if (isSegmentValid(new_state, final_state)) {
        tree.push_back(final_state);
        return buildLocalPath(tree, static_cast<int>(tree.size()) - 1);
      }
      return buildLocalPath(tree, new_index);
    }
  }

  int best_id = 0;
  double best_dist = std::numeric_limits<double>::max();
  for (size_t i = 0; i < tree.size(); ++i) {
    const double d = distance(tree[i].x, tree[i].y, goal.x, goal.y);
    if (d < best_dist) {
      best_dist = d;
      best_id = static_cast<int>(i);
    }
  }

  if (best_id == 0 || best_dist > lookahead_dist_ * 2.0) {
    return {};
  }
  return buildLocalPath(tree, best_id);
}

RRTLocalController::State RRTLocalController::propagate(const State & from, double v, double w, double duration) const
{
  State s = from;
  const int steps = std::max(1, static_cast<int>(std::ceil(duration / integration_dt_)));
  const double dt = duration / static_cast<double>(steps);
  for (int i = 0; i < steps; ++i) {
    s.x += v * std::cos(s.yaw) * dt;
    s.y += v * std::sin(s.yaw) * dt;
    s.yaw = angles::normalize_angle(s.yaw + w * dt);
  }
  s.parent = -1;
  return s;
}

bool RRTLocalController::isStateValid(double wx, double wy) const
{
  unsigned int mx = 0;
  unsigned int my = 0;
  if (!costmap_->worldToMap(wx, wy, mx, my)) {
    return false;
  }
  const unsigned char cost = costmap_->getCost(mx, my);
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return false;
  }
  if (static_cast<double>(cost) >= lethal_cost_threshold_) {
    return false;
  }
  if (use_terrain_grid_ && terrainCost(wx, wy) >= terrain_lethal_threshold_) {
    return false;
  }
  return true;
}

bool RRTLocalController::isSegmentValid(const State & from, const State & to) const
{
  const double d = distance(from.x, from.y, to.x, to.y);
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

int RRTLocalController::nearest(const std::vector<State> & tree, const State & sample) const
{
  int best = 0;
  double best_dist = std::numeric_limits<double>::max();
  for (size_t i = 0; i < tree.size(); ++i) {
    const double d = distance(tree[i].x, tree[i].y, sample.x, sample.y);
    if (d < best_dist) {
      best_dist = d;
      best = static_cast<int>(i);
    }
  }
  return best;
}

double RRTLocalController::distance(double ax, double ay, double bx, double by) const
{
  return std::hypot(ax - bx, ay - by);
}

std::vector<RRTLocalController::State> RRTLocalController::buildLocalPath(
  const std::vector<State> & tree, int last_index) const
{
  std::vector<State> reversed;
  int idx = last_index;
  while (idx >= 0) {
    reversed.push_back(tree[static_cast<size_t>(idx)]);
    idx = tree[static_cast<size_t>(idx)].parent;
  }
  std::reverse(reversed.begin(), reversed.end());
  return reversed;
}

geometry_msgs::msg::TwistStamped RRTLocalController::trackPath(
  const geometry_msgs::msg::PoseStamped & pose,
  const std::vector<State> & local_path) const
{
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = clock_->now();
  cmd.header.frame_id = pose.header.frame_id;

  const State & target = local_path[std::min<size_t>(1, local_path.size() - 1)];
  const double yaw = tf2::getYaw(pose.pose.orientation);
  const double target_yaw = std::atan2(target.y - pose.pose.position.y, target.x - pose.pose.position.x);
  const double yaw_error = angles::shortest_angular_distance(yaw, target_yaw);
  const double dist = distance(pose.pose.position.x, pose.pose.position.y, target.x, target.y);

  double max_v = max_vel_x_;
  if (current_speed_limit_ > 0.0) {
    if (speed_limit_is_percentage_) {
      max_v = max_vel_x_ * current_speed_limit_ / 100.0;
    } else {
      max_v = std::min(max_vel_x_, current_speed_limit_);
    }
  }

  double v = std::min(max_v, std::max(min_turning_linear_speed_, dist));
  if (std::abs(yaw_error) > 0.8) {
    v = min_turning_linear_speed_;
  }
  double w = std::clamp(k_yaw_ * yaw_error, min_vel_theta_, max_vel_theta_);

  cmd.twist.linear.x = v;
  cmd.twist.linear.y = 0.0;
  cmd.twist.angular.z = w;
  return cmd;
}

void RRTLocalController::terrainCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  terrain_grid_ = msg;
}

int RRTLocalController::terrainCost(double wx, double wy) const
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

PLUGINLIB_EXPORT_CLASS(fishbot_rrt_planner::RRTLocalController, nav2_core::Controller)
