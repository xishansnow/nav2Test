#ifndef MO_GLOBAL_PLANNER__MO_TYPES_HPP_
#define MO_GLOBAL_PLANNER__MO_TYPES_HPP_

#include <vector>
#include <cfloat>
#include <cmath>

namespace mo_global_planner
{

struct CostVector
{
  double path_length = 0.0;   // cumulative path length (m)
  double smoothness = 0.0;    // cumulative heading change (rad)
  double clearance = 0.0;     // cumulative inverse clearance (lower is better)
  double energy = 0.0;        // cumulative energy cost

  CostVector operator+(const CostVector & other) const
  {
    return {
      path_length + other.path_length,
      smoothness + other.smoothness,
      clearance + other.clearance,
      energy + other.energy
    };
  }

  CostVector operator-(const CostVector & other) const
  {
    return {
      path_length - other.path_length,
      smoothness - other.smoothness,
      clearance - other.clearance,
      energy - other.energy
    };
  }

  CostVector & operator+=(const CostVector & other)
  {
    path_length += other.path_length;
    smoothness += other.smoothness;
    clearance += other.clearance;
    energy += other.energy;
    return *this;
  }

  // Pareto dominance: this ≺ other iff all components are ≤ and at least one is <
  bool dominates(const CostVector & other) const
  {
    bool at_least_one_strictly_better = false;
    if (path_length > other.path_length) return false;
    if (path_length < other.path_length) at_least_one_strictly_better = true;
    if (smoothness > other.smoothness) return false;
    if (smoothness < other.smoothness) at_least_one_strictly_better = true;
    if (clearance > other.clearance) return false;
    if (clearance < other.clearance) at_least_one_strictly_better = true;
    if (energy > other.energy) return false;
    if (energy < other.energy) at_least_one_strictly_better = true;
    return at_least_one_strictly_better;
  }

  // ε-dominance: each component rounded to epsilon buckets
  bool epsilonDominates(const CostVector & other, const CostVector & eps) const
  {
    CostVector a = this->roundToEpsilon(eps);
    CostVector b = other.roundToEpsilon(eps);
    return a.dominates(b);
  }

  CostVector roundToEpsilon(const CostVector & eps) const
  {
    return {
      std::floor(path_length / eps.path_length) * eps.path_length,
      std::floor(smoothness / eps.smoothness) * eps.smoothness,
      std::floor(clearance / eps.clearance) * eps.clearance,
      std::floor(energy / eps.energy) * eps.energy
    };
  }
};

// Scalarization: weighted sum for final path selection
inline double weightedSum(const CostVector & v, const CostVector & w)
{
  return w.path_length * v.path_length +
         w.smoothness * v.smoothness +
         w.clearance * v.clearance +
         w.energy * v.energy;
}

struct MoNode
{
  unsigned int x, y;         // costmap cell coordinates
  double theta;              // heading (rad), used for smoothness
  CostVector g;              // accumulated cost from start
  CostVector h;              // heuristic to goal
  MoNode * parent = nullptr;

  double fWeightedSum(const CostVector & w) const
  {
    return weightedSum(g + h, w);
  }

  // Lexicographic order for tiebreaking in open list
  static bool lexicographicLess(const MoNode & a, const MoNode & b)
  {
    if (a.g.path_length != b.g.path_length) return a.g.path_length < b.g.path_length;
    if (a.g.smoothness != b.g.smoothness) return a.g.smoothness < b.g.smoothness;
    if (a.g.clearance != b.g.clearance) return a.g.clearance < b.g.clearance;
    return a.g.energy < b.g.energy;
  }
};

}  // namespace mo_global_planner

#endif  // MO_GLOBAL_PLANNER__MO_TYPES_HPP_
