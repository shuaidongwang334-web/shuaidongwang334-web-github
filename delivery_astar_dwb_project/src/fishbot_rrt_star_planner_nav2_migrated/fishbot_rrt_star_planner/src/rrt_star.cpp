#include "fishbot_rrt_star_planner/rrt_star.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <list>
#include <utility>

namespace fishbot_rrt_star_planner
{

RRTStar::RRTStar(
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
  bool allow_unknown)
: start_point_(start_point),
  goal_point_(goal_point),
  costmap_(costmap),
  radius_(radius),
  max_num_nodes_(max_num_nodes),
  min_num_nodes_(min_num_nodes),
  goal_tolerance_(goal_tolerance),
  epsilon_(epsilon),
  goal_sample_rate_(goal_sample_rate),
  collision_detector_(costmap, obstacle_cost_threshold, allow_unknown)
{
  nodes_.reserve(max_num_nodes_);
  random_x_.setRange(min_x, max_x);
  random_y_.setRange(min_y, max_y);
  random_probability_.setRange(0.0, 1.0);
}

bool RRTStar::pathPlanning(std::list<std::pair<double, double>> & path)
{
  path.clear();
  nodes_.clear();
  node_count_ = 0;
  goal_reached_ = false;

  if (collision_detector_.isThisPointCollides(start_point_.first, start_point_.second)) {
    return false;
  }

  if (collision_detector_.isThisPointCollides(goal_point_.first, goal_point_.second)) {
    return false;
  }

  createNewNode(start_point_.first, start_point_.second, -1);

  constexpr int max_sampling_attempts = 200;
  while (nodes_.size() < max_num_nodes_) {
    bool found_next = false;

    for (int attempt = 0; attempt < max_sampling_attempts && !found_next; ++attempt) {
      const auto p_rand = sampleFree();
      const int nearest_id = getNearestNodeId(p_rand);
      const Node nearest_node = nodes_[nearest_id];
      const auto p_new = steer(nearest_node.x, nearest_node.y, p_rand.first, p_rand.second);

      if (!collision_detector_.isThisPointCollides(p_new.first, p_new.second) &&
        !collision_detector_.isThereObstacleBetween(nearest_node, p_new))
      {
        createNewNode(p_new.first, p_new.second, nearest_node.node_id);
        found_next = true;

        if (!goal_reached_ && isGoalReached(p_new) &&
          !collision_detector_.isThereObstacleBetween(nodes_.back(), goal_point_))
        {
          goal_reached_ = true;
          goal_node_ = Node(goal_point_.first, goal_point_.second, node_count_, nodes_.back().node_id);
          goal_node_.cost = nodes_.back().cost +
            euclideanDistance2D(nodes_.back().x, nodes_.back().y, goal_point_.first, goal_point_.second);
        }
      }
    }

    if (goal_reached_ && nodes_.size() >= min_num_nodes_) {
      computeFinalPath(path);
      return !path.empty();
    }

    if (!found_next) {
      return false;
    }
  }

  return false;
}

std::pair<double, double> RRTStar::sampleFree()
{
  if (random_probability_.generate() < goal_sample_rate_) {
    return goal_point_;
  }

  return std::make_pair(random_x_.generate(), random_y_.generate());
}

int RRTStar::getNearestNodeId(const std::pair<double, double> & point) const
{
  int nearest_id = 0;
  double nearest_dist = std::numeric_limits<double>::max();

  for (const auto & node : nodes_) {
    const double dist = euclideanDistance2D(node.x, node.y, point.first, point.second);
    if (dist < nearest_dist) {
      nearest_dist = dist;
      nearest_id = node.node_id;
    }
  }

  return nearest_id;
}

void RRTStar::createNewNode(double x, double y, int node_nearest_id)
{
  Node new_node(x, y, node_count_, node_nearest_id);
  nodes_.emplace_back(new_node);

  if (node_nearest_id != -1) {
    chooseParent(node_nearest_id);
    rewire();
  }

  ++node_count_;
}

void RRTStar::chooseParent(int node_nearest_id)
{
  Node parent_node = nodes_[node_nearest_id];
  Node & new_node = nodes_.back();

  for (const auto & node : nodes_) {
    if (node.node_id == new_node.node_id) {
      continue;
    }

    const double nodes_dist = euclideanDistance2D(node.x, node.y, new_node.x, new_node.y);
    if (nodes_dist < radius_) {
      const double current_cost = parent_node.cost +
        euclideanDistance2D(parent_node.x, parent_node.y, new_node.x, new_node.y);
      const double candidate_cost = node.cost + nodes_dist;

      if (candidate_cost < current_cost && !collision_detector_.isThereObstacleBetween(node, new_node)) {
        parent_node = node;
      }
    }
  }

  new_node.cost = parent_node.cost + euclideanDistance2D(parent_node.x, parent_node.y, new_node.x, new_node.y);
  new_node.parent_id = parent_node.node_id;
}

void RRTStar::rewire()
{
  const Node new_node = nodes_.back();

  for (auto & node : nodes_) {
    if (node.node_id == new_node.node_id || node.parent_id == new_node.node_id) {
      continue;
    }

    const double nodes_dist = euclideanDistance2D(node.x, node.y, new_node.x, new_node.y);
    if (nodes_dist < radius_) {
      const double candidate_cost = new_node.cost + nodes_dist;
      if (candidate_cost < node.cost && !collision_detector_.isThereObstacleBetween(node, new_node)) {
        node.parent_id = new_node.node_id;
        node.cost = candidate_cost;
      }
    }
  }
}

std::pair<double, double> RRTStar::steer(double x1, double y1, double x2, double y2) const
{
  const double dist = euclideanDistance2D(x1, y1, x2, y2);
  if (dist <= epsilon_) {
    return std::make_pair(x2, y2);
  }

  const double theta = std::atan2(y2 - y1, x2 - x1);
  return std::make_pair(x1 + epsilon_ * std::cos(theta), y1 + epsilon_ * std::sin(theta));
}

std::vector<Node> RRTStar::getNodes() const
{
  return nodes_;
}

void RRTStar::computeFinalPath(std::list<std::pair<double, double>> & path) const
{
  path.clear();

  path.push_front(std::make_pair(goal_node_.x, goal_node_.y));
  int current_id = goal_node_.parent_id;

  while (current_id >= 0 && current_id < static_cast<int>(nodes_.size())) {
    const Node & current_node = nodes_[current_id];
    path.push_front(std::make_pair(current_node.x, current_node.y));
    current_id = current_node.parent_id;
  }
}

bool RRTStar::isGoalReached(const std::pair<double, double> & p_new) const
{
  return euclideanDistance2D(p_new.first, p_new.second, goal_point_.first, goal_point_.second) <
         goal_tolerance_;
}

}  // namespace fishbot_rrt_star_planner
