#ifndef FISHBOT_RRT_PLANNER__RRT_GLOBAL_PLANNER_HPP_
#define FISHBOT_RRT_PLANNER__RRT_GLOBAL_PLANNER_HPP_

#include <memory>
#include <random>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

namespace fishbot_rrt_planner
{

class RRTGlobalPlanner : public nav2_core::GlobalPlanner
{
public:
  RRTGlobalPlanner();
  ~RRTGlobalPlanner() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override;

private:
  struct Node2D
  {
    double x{0.0};
    double y{0.0};
    int parent{-1};
  };

  double distance(const Node2D & a, const Node2D & b) const;
  int nearest(const std::vector<Node2D> & tree, const Node2D & sample) const;
  Node2D steer(const Node2D & from, const Node2D & to) const;
  Node2D sampleFree(const geometry_msgs::msg::PoseStamped & goal);
  bool isStateValid(double wx, double wy) const;
  bool isSegmentValid(const Node2D & from, const Node2D & to) const;
  nav_msgs::msg::Path buildPath(
    const std::vector<Node2D> & tree,
    int last_index,
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) const;
  void smoothPath(nav_msgs::msg::Path & path) const;
  void terrainCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  int terrainCost(double wx, double wy) const;

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  rclcpp::Logger logger_{rclcpp::get_logger("RRTGlobalPlanner")};
  rclcpp::Clock::SharedPtr clock_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr terrain_sub_;
  nav_msgs::msg::OccupancyGrid::SharedPtr terrain_grid_;

  std::mt19937 rng_;
  double step_size_{0.35};
  double goal_tolerance_{0.35};
  double goal_bias_{0.15};
  double collision_check_resolution_{0.05};
  double lethal_cost_threshold_{253.0};
  int max_iterations_{6000};
  bool allow_unknown_{false};
  bool smooth_path_{true};
  bool use_terrain_grid_{false};
  int terrain_lethal_threshold_{85};
  std::string terrain_grid_topic_{"/traversability_grid"};
};

}  // namespace fishbot_rrt_planner

#endif  // FISHBOT_RRT_PLANNER__RRT_GLOBAL_PLANNER_HPP_
