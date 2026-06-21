#ifndef FISHBOT_RRT_STAR_PLANNER__RRT_STAR_HPP_
#define FISHBOT_RRT_STAR_PLANNER__RRT_STAR_HPP_

#include <list>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/costmap_2d.hpp"

#include "fishbot_rrt_star_planner/collision_detector.hpp"
#include "fishbot_rrt_star_planner/node.hpp"
#include "fishbot_rrt_star_planner/random_double_generator.hpp"

namespace fishbot_rrt_star_planner
{

class RRTStar
{
public:
  RRTStar(
    const std::pair<double, double> & start_point,
    const std::pair<double, double> & goal_point,
    nav2_costmap_2d::Costmap2D * costmap,
    double goal_tolerance,
    double radius,
    double epsilon,
    unsigned int max_num_nodes,
    unsigned int min_num_nodes,
    double min_x,
    double max_x,
    double min_y,
    double max_y,
    double goal_sample_rate,
    unsigned char obstacle_cost_threshold,
    bool allow_unknown);

  bool pathPlanning(std::list<std::pair<double, double>> & path);

  std::pair<double, double> sampleFree();
  int getNearestNodeId(const std::pair<double, double> & point) const;
  void createNewNode(double x, double y, int node_nearest_id);
  void chooseParent(int node_nearest_id);
  void rewire();
  std::pair<double, double> steer(double x1, double y1, double x2, double y2) const;
  std::vector<Node> getNodes() const;
  void computeFinalPath(std::list<std::pair<double, double>> & path) const;
  bool isGoalReached(const std::pair<double, double> & p_new) const;

private:
  std::pair<double, double> start_point_;
  std::pair<double, double> goal_point_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  std::vector<Node> nodes_;
  RandomDoubleGenerator random_x_;
  RandomDoubleGenerator random_y_;
  RandomDoubleGenerator random_probability_;
  int node_count_{0};
  double radius_{1.0};
  unsigned int max_num_nodes_{5000};
  unsigned int min_num_nodes_{500};
  double goal_tolerance_{0.5};
  double epsilon_{0.2};
  double goal_sample_rate_{0.05};
  bool goal_reached_{false};
  Node goal_node_;
  CollisionDetector collision_detector_;
};

}  // namespace fishbot_rrt_star_planner

#endif  // FISHBOT_RRT_STAR_PLANNER__RRT_STAR_HPP_
