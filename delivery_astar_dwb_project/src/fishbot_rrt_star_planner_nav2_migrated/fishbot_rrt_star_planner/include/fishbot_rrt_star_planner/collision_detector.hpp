#ifndef FISHBOT_RRT_STAR_PLANNER__COLLISION_DETECTOR_HPP_
#define FISHBOT_RRT_STAR_PLANNER__COLLISION_DETECTOR_HPP_

#include <utility>

#include "nav2_costmap_2d/costmap_2d.hpp"
#include "fishbot_rrt_star_planner/node.hpp"
#include "nav2_costmap_2d/cost_values.hpp"

namespace fishbot_rrt_star_planner
{

class CollisionDetector
{
public:
  CollisionDetector(
    nav2_costmap_2d::Costmap2D * costmap,
    unsigned char obstacle_cost_threshold,
    bool allow_unknown);

  bool isThisPointCollides(double wx, double wy) const;
  bool isThereObstacleBetween(const Node & node, const std::pair<double, double> & point) const;
  bool isThereObstacleBetween(const Node & node1, const Node & node2) const;

private:
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  unsigned char obstacle_cost_threshold_{nav2_costmap_2d::LETHAL_OBSTACLE};
  bool allow_unknown_{false};
};

}  // namespace fishbot_rrt_star_planner

#endif  // FISHBOT_RRT_STAR_PLANNER__COLLISION_DETECTOR_HPP_
