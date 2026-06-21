#ifndef FISHBOT_RRT_STAR_PLANNER__RANDOM_DOUBLE_GENERATOR_HPP_
#define FISHBOT_RRT_STAR_PLANNER__RANDOM_DOUBLE_GENERATOR_HPP_

#include <random>

namespace fishbot_rrt_star_planner
{

class RandomDoubleGenerator
{
public:
  RandomDoubleGenerator();
  void setRange(double min_value, double max_value);
  double generate();

private:
  std::mt19937 generator_;
  double min_value_{-1.0};
  double max_value_{1.0};
};

}  // namespace fishbot_rrt_star_planner

#endif  // FISHBOT_RRT_STAR_PLANNER__RANDOM_DOUBLE_GENERATOR_HPP_
