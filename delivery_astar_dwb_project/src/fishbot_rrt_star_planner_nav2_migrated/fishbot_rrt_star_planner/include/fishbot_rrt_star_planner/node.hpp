#ifndef FISHBOT_RRT_STAR_PLANNER__NODE_HPP_
#define FISHBOT_RRT_STAR_PLANNER__NODE_HPP_

#include <cmath>

namespace fishbot_rrt_star_planner
{

inline double euclideanDistance2D(double x1, double y1, double x2, double y2)
{
  return std::hypot(x1 - x2, y1 - y2);
}

struct Node
{
  double x{0.0};
  double y{0.0};
  int node_id{-1};
  int parent_id{-1};
  double cost{0.0};

  Node() = default;

  Node(double px, double py, int node_index, int parent_index)
  : x(px), y(py), node_id(node_index), parent_id(parent_index) {}

  bool operator==(const Node & node) const
  {
    return node_id == node.node_id;
  }

  bool operator!=(const Node & node) const
  {
    return !(*this == node);
  }
};

}  // namespace fishbot_rrt_star_planner

#endif  // FISHBOT_RRT_STAR_PLANNER__NODE_HPP_
