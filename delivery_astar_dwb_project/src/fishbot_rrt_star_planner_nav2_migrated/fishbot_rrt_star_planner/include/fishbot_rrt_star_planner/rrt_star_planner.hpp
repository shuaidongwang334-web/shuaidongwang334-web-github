#ifndef FISHBOT_RRT_STAR_PLANNER__RRT_STAR_PLANNER_HPP_
#define FISHBOT_RRT_STAR_PLANNER__RRT_STAR_PLANNER_HPP_

#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

#include "fishbot_rrt_star_planner/rrt_star.hpp"

namespace fishbot_rrt_star_planner
{

class RRTStarPlanner : public nav2_core::GlobalPlanner
{
public:
  RRTStarPlanner() = default;
  ~RRTStarPlanner() override = default;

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
  void declareParameters();
  void readParameters();
  nav_msgs::msg::Path convertPathToMsg(const std::list<std::pair<double, double>> & raw_path) const;

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  std::string global_frame_;

  int max_num_nodes_{5000};
  int min_num_nodes_{500};
  double epsilon_{0.20};
  double radius_{1.0};
  double goal_tolerance_{0.50};
  double goal_sample_rate_{0.05};
  int obstacle_cost_threshold_{253};
  bool allow_unknown_{false};
  double sampling_padding_{0.0};
};

}  // namespace fishbot_rrt_star_planner

#endif  // FISHBOT_RRT_STAR_PLANNER__RRT_STAR_PLANNER_HPP_
