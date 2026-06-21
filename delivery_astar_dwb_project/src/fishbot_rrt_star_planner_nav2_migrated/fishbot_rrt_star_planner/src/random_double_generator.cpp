#include "fishbot_rrt_star_planner/random_double_generator.hpp"

#include <algorithm>
#include <random>

namespace fishbot_rrt_star_planner
{

RandomDoubleGenerator::RandomDoubleGenerator()
{
  std::random_device rd;
  generator_ = std::mt19937(rd());
}

void RandomDoubleGenerator::setRange(double min_value, double max_value)
{
  min_value_ = std::min(min_value, max_value);
  max_value_ = std::max(min_value, max_value);
}

double RandomDoubleGenerator::generate()
{
  std::uniform_real_distribution<double> distribution(min_value_, max_value_);
  return distribution(generator_);
}

}  // namespace fishbot_rrt_star_planner
