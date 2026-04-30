#ifndef MO_GLOBAL_PLANNER__MO_ASTAR_HPP_
#define MO_GLOBAL_PLANNER__MO_ASTAR_HPP_

#include <vector>
#include <list>
#include <unordered_set>
#include <cfloat>
#include <cmath>
#include <algorithm>

#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "mo_global_planner/mo_types.hpp"

namespace mo_global_planner
{

struct MoAStarConfig
{
  unsigned int max_iterations = 200000;
  double max_planning_time = 5.0;
  double tolerance = 0.5;           // goal tolerance (m)
  bool traverse_unknown = true;
  double neutral_cost = 50.0;
  double cost_travel_multiplier = 2.0;

  // ε-dominance bucket sizes (0 = disabled)
  double eps_length = 0.1;
  double eps_smoothness = 0.05;
  double eps_clearance = 0.1;
  double eps_energy = 0.5;
};

class MoAStar
{
public:
  MoAStar();

  void setConfig(const MoAStarConfig & config);
  void setCostmap(nav2_costmap_2d::Costmap2D * costmap);

  // Main search: return non-dominated paths reaching goal
  std::vector<std::vector<MoNode>> search(
    unsigned int start_x, unsigned int start_y,
    unsigned int goal_x, unsigned int goal_y,
    const CostVector & weights);

  void setStartHeading(double theta) { start_theta_ = theta; }

private:
  CostVector computeH(unsigned int x, unsigned int y, unsigned int gx, unsigned int gy);
  CostVector computeDeltaG(const MoNode & parent, const MoNode & child);
  double distToObstacle(unsigned int x, unsigned int y);
  void getNeighbors(const MoNode & node, std::vector<MoNode> & neighbors);
  uint64_t nodeKey(unsigned int x, unsigned int y) const;
  bool isCollisionFree(unsigned int x, unsigned int y) const;

  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  MoAStarConfig cfg_;
  double start_theta_{0.0};
  unsigned int size_x_{0}, size_y_{0};
  unsigned int goal_x_{0}, goal_y_{0};
  CostVector weights_;
};

}  // namespace mo_global_planner

#endif  // MO_GLOBAL_PLANNER__MO_ASTAR_HPP_
