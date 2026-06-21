#include "fishbot_rrt_star_planner/collision_detector.hpp"

#include <cmath>
#include <utility>
#include "nav2_costmap_2d/cost_values.hpp"
namespace fishbot_rrt_star_planner
{

CollisionDetector::CollisionDetector(
  nav2_costmap_2d::Costmap2D * costmap,
  unsigned char obstacle_cost_threshold,
  bool allow_unknown)
: costmap_(costmap),
  obstacle_cost_threshold_(obstacle_cost_threshold),
  allow_unknown_(allow_unknown)
{
}

bool CollisionDetector::isThisPointCollides(double wx, double wy) const
{
  if (costmap_ == nullptr) {
    return false;
  }

  unsigned int mx = 0;
  unsigned int my = 0;
  if (!costmap_->worldToMap(wx, wy, mx, my)) {
    return true;
  }

  const unsigned char cost = costmap_->getCost(mx, my);
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return !allow_unknown_;
  }

  return cost >= obstacle_cost_threshold_;
}

bool CollisionDetector::isThereObstacleBetween(
  const Node & node,
  const std::pair<double, double> & point) const
{
  if (costmap_ == nullptr) {
    return false;
  }

  const double dist = euclideanDistance2D(node.x, node.y, point.first, point.second);
  const double resolution = costmap_->getResolution();
  const int steps_number = std::max(1, static_cast<int>(std::ceil(dist / resolution)));

  for (int i = 0; i <= steps_number; ++i) {
    const double ratio = static_cast<double>(i) / static_cast<double>(steps_number);
    const double x = node.x + ratio * (point.first - node.x);
    const double y = node.y + ratio * (point.second - node.y);
    if (isThisPointCollides(x, y)) {
      return true;
    }
  }

  return false;
}

bool CollisionDetector::isThereObstacleBetween(const Node & node1, const Node & node2) const
{
  return isThereObstacleBetween(node1, std::make_pair(node2.x, node2.y));
}

}  // namespace fishbot_rrt_star_planner
