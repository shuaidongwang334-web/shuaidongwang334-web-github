#ifndef FISHBOT_RRT_PLANNER__RRT_LOCAL_CONTROLLER_HPP_
#define FISHBOT_RRT_PLANNER__RRT_LOCAL_CONTROLLER_HPP_

#include <memory>
#include <random>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

namespace fishbot_rrt_planner
{

class RRTLocalController : public nav2_core::Controller
{
public:
  RRTLocalController();
  ~RRTLocalController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setPlan(const nav_msgs::msg::Path & path) override;
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

private:
  struct State
  {
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
    int parent{-1};
  };

  geometry_msgs::msg::PoseStamped getLookaheadPoint(const geometry_msgs::msg::PoseStamped & pose) const;
  std::vector<State> runLocalRRT(const State & start, const State & goal);
  State propagate(const State & from, double v, double w, double duration) const;
  bool isStateValid(double wx, double wy) const;
  bool isSegmentValid(const State & from, const State & to) const;
  int nearest(const std::vector<State> & tree, const State & sample) const;
  double distance(double ax, double ay, double bx, double by) const;
  std::vector<State> buildLocalPath(const std::vector<State> & tree, int last_index) const;
  geometry_msgs::msg::TwistStamped trackPath(
    const geometry_msgs::msg::PoseStamped & pose,
    const std::vector<State> & local_path) const;
  void terrainCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  int terrainCost(double wx, double wy) const;

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  rclcpp::Logger logger_{rclcpp::get_logger("RRTLocalController")};
  rclcpp::Clock::SharedPtr clock_;

  nav_msgs::msg::Path global_plan_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr terrain_sub_;
  nav_msgs::msg::OccupancyGrid::SharedPtr terrain_grid_;

  std::mt19937 rng_;
  int max_iterations_{500};
  double local_goal_tolerance_{0.35};
  double lookahead_dist_{1.5};
  double rollout_time_{0.8};
  double integration_dt_{0.1};
  double max_vel_x_{0.30};
  double min_vel_x_{0.02};
  double max_vel_theta_{1.0};
  double min_vel_theta_{-1.0};
  double goal_bias_{0.25};
  double collision_check_resolution_{0.05};
  double lethal_cost_threshold_{253.0};
  double k_yaw_{1.4};
  double min_turning_linear_speed_{0.06};
  bool use_terrain_grid_{false};
  int terrain_lethal_threshold_{85};
  std::string terrain_grid_topic_{"/traversability_grid"};
  double current_speed_limit_{0.0};
  bool speed_limit_is_percentage_{false};
};

}  // namespace fishbot_rrt_planner

#endif  // FISHBOT_RRT_PLANNER__RRT_LOCAL_CONTROLLER_HPP_
