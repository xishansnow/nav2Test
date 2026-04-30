#include "mo_global_planner/mo_global_planner.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <queue>
#include <chrono>
#include <limits>

namespace mo_global_planner
{

// ============================================================================
// MoAStar Implementation
// ============================================================================

MoAStar::MoAStar() = default;

void MoAStar::setConfig(const MoAStarConfig & config)
{
  cfg_ = config;
}

void MoAStar::setCostmap(nav2_costmap_2d::Costmap2D * costmap)
{
  costmap_ = costmap;
  size_x_ = costmap->getSizeInCellsX();
  size_y_ = costmap->getSizeInCellsY();
}

uint64_t MoAStar::nodeKey(unsigned int x, unsigned int y) const
{
  return static_cast<uint64_t>(y) * size_x_ + x;
}

bool MoAStar::isCollisionFree(unsigned int x, unsigned int y) const
{
  if (x >= size_x_ || y >= size_y_) return false;
  unsigned char cost = costmap_->getCost(x, y);
  if (cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) return false;
  if (cost == nav2_costmap_2d::NO_INFORMATION && !cfg_.traverse_unknown) return false;
  return true;
}

double MoAStar::distToObstacle(unsigned int x, unsigned int y)
{
  // Approximate: sample nearby cells for minimum cost → distance heuristic
  double min_dist = 10.0;
  for (int dy = -10; dy <= 10; ++dy) {
    for (int dx = -10; dx <= 10; ++dx) {
      int nx = static_cast<int>(x) + dx;
      int ny = static_cast<int>(y) + dy;
      if (nx < 0 || static_cast<unsigned int>(nx) >= size_x_ ||
          ny < 0 || static_cast<unsigned int>(ny) >= size_y_) continue;
      unsigned char c = costmap_->getCost(nx, ny);
      if (c >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
        double d = std::sqrt(dx * dx + dy * dy) * costmap_->getResolution();
        if (d < min_dist) min_dist = d;
      }
    }
  }
  return min_dist;
}

CostVector MoAStar::computeH(unsigned int x, unsigned int y, unsigned int gx, unsigned int gy)
{
  double dx = (static_cast<double>(x) - gx) * costmap_->getResolution();
  double dy = (static_cast<double>(y) - gy) * costmap_->getResolution();
  double dist = std::sqrt(dx * dx + dy * dy);

  CostVector h;
  h.path_length = dist * cfg_.neutral_cost * cfg_.cost_travel_multiplier;
  h.smoothness = 0.0;    // admissible lower bound
  h.clearance = 0.0;     // admissible lower bound
  h.energy = dist * cfg_.neutral_cost * cfg_.cost_travel_multiplier;
  return h;
}

CostVector MoAStar::computeDeltaG(const MoNode & parent, const MoNode & child)
{
  double dx = (static_cast<double>(child.x) - parent.x) * costmap_->getResolution();
  double dy = (static_cast<double>(child.y) - parent.y) * costmap_->getResolution();
  double dist = std::sqrt(dx * dx + dy * dy);

  unsigned char cost = costmap_->getCost(child.x, child.y);
  double cost_factor = static_cast<double>(cost) / 254.0;

  double dtheta = std::fabs(child.theta - parent.theta);
  if (dtheta > M_PI) dtheta = 2.0 * M_PI - dtheta;

  double obs_dist = distToObstacle(child.x, child.y);
  double clearance_term = std::max(0.0, 0.55 - obs_dist);  // inflation_radius = 0.55

  CostVector dg;
  dg.path_length = dist;
  dg.smoothness = dtheta;
  dg.clearance = clearance_term;
  dg.energy = dist * (1.0 + cost_factor) + dtheta * 0.5;
  return dg;
}

void MoAStar::getNeighbors(const MoNode & node, std::vector<MoNode> & neighbors)
{
  neighbors.clear();
  static const int dx8[8] = {1, 1, 0, -1, -1, -1, 0, 1};
  static const int dy8[8] = {0, 1, 1, 1, 0, -1, -1, -1};

  for (int i = 0; i < 8; ++i) {
    unsigned int nx = node.x + dx8[i];
    unsigned int ny = node.y + dy8[i];
    if (!isCollisionFree(nx, ny)) continue;

    MoNode n;
    n.x = nx;
    n.y = ny;
    n.theta = std::atan2(dy8[i], dx8[i]);
    n.parent = const_cast<MoNode *>(&node);
    n.g = node.g + computeDeltaG(node, n);
    n.h = computeH(nx, ny, goal_x_, goal_y_);
    neighbors.push_back(n);
  }
}

std::vector<std::vector<MoNode>> MoAStar::search(
  unsigned int start_x, unsigned int start_y,
  unsigned int goal_x, unsigned int goal_y,
  const CostVector & weights)
{
  goal_x_ = goal_x;
  goal_y_ = goal_y;
  weights_ = weights;

  double tolerance_cells = cfg_.tolerance / costmap_->getResolution();

  // ε-dominance bucket sizes
  CostVector eps{cfg_.eps_length, cfg_.eps_smoothness, cfg_.eps_clearance, cfg_.eps_energy};

  // Open list: Pareto front, sorted by lexicographic order for deterministic tiebreaking
  std::list<MoNode> open_list;

  // Closed set: best known cost vector per cell
  // Each cell maps to list of non-dominated cost vectors found so far
  std::unordered_map<uint64_t, std::vector<CostVector>> closed_map;

  // Start node
  MoNode start_node;
  start_node.x = start_x;
  start_node.y = start_y;
  start_node.theta = start_theta_;
  start_node.g = CostVector{0, 0, 0, 0};
  start_node.h = computeH(start_x, start_y, goal_x, goal_y);
  open_list.push_back(start_node);

  std::vector<std::vector<MoNode>> pareto_paths;
  unsigned int iter = 0;
  auto t_start = std::chrono::steady_clock::now();

  while (!open_list.empty() && iter < cfg_.max_iterations) {
    // Time check
    auto t_now = std::chrono::steady_clock::now();
    double elapsed = std::chrono::duration<double>(t_now - t_start).count();
    if (elapsed > cfg_.max_planning_time) break;

    // Pop front (lowest lexicographic priority for deterministic search)
    MoNode current = open_list.front();
    open_list.pop_front();
    iter++;

    // Check if reached goal
    double dx = (static_cast<double>(current.x) - goal_x) * costmap_->getResolution();
    double dy = (static_cast<double>(current.y) - goal_y) * costmap_->getResolution();
    if (std::sqrt(dx * dx + dy * dy) <= tolerance_cells * costmap_->getResolution()) {
      // Backtrace path
      std::vector<MoNode> path;
      MoNode * n = &current;
      while (n) {
        path.push_back(*n);
        n = n->parent;
      }
      std::reverse(path.begin(), path.end());
      pareto_paths.push_back(path);

      // Continue search for more Pareto-optimal paths
      if (pareto_paths.size() >= 10) break;  // limit paths found
      continue;
    }

    // Expand
    std::vector<MoNode> neighbors;
    getNeighbors(current, neighbors);

    for (auto & child : neighbors) {
      uint64_t key = nodeKey(child.x, child.y);
      auto & closed_vec = closed_map[key];

      // Check if child is dominated by any closed node
      bool dominated = false;
      for (auto & closed_cost : closed_vec) {
        if (closed_cost.epsilonDominates(child.g, eps) ||
            (closed_cost.dominates(child.g) &&
             weightedSum(closed_cost, weights) <= weightedSum(child.g, weights)))
        {
          dominated = true;
          break;
        }
      }
      if (dominated) continue;

      // Remove closed nodes dominated by child
      closed_vec.erase(
        std::remove_if(closed_vec.begin(), closed_vec.end(),
          [&](const CostVector & cv) { return child.g.epsilonDominates(cv, eps); }),
        closed_vec.end());
      closed_vec.push_back(child.g);

      // Insert into open list, maintaining lexicographic order
      auto insert_pos = open_list.begin();
      while (insert_pos != open_list.end() &&
             MoNode::lexicographicLess(*insert_pos, child)) {
        ++insert_pos;
      }
      open_list.insert(insert_pos, child);
    }
  }

  return pareto_paths;
}

// ============================================================================
// MoGlobalPlanner Implementation
// ============================================================================

void MoGlobalPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  costmap_ros_ = costmap_ros;
  tf_ = tf;
  planner_name_ = name;

  auto node = parent.lock();
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".max_iterations", rclcpp::ParameterValue(200000));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".max_planning_time", rclcpp::ParameterValue(5.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".tolerance", rclcpp::ParameterValue(0.5));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".allow_unknown", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".cost_travel_multiplier", rclcpp::ParameterValue(2.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".neutral_cost", rclcpp::ParameterValue(50.0));

  // Weights
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".w_length", rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".w_smoothness", rclcpp::ParameterValue(0.5));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".w_clearance", rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".w_energy", rclcpp::ParameterValue(0.3));

  // Selection strategy
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".select_strategy", rclcpp::ParameterValue("weighted_sum"));

  node->get_parameter(name + ".max_iterations", config_.max_iterations);
  node->get_parameter(name + ".max_planning_time", config_.max_planning_time);
  node->get_parameter(name + ".tolerance", config_.tolerance);
  node->get_parameter(name + ".allow_unknown", config_.traverse_unknown);
  node->get_parameter(name + ".cost_travel_multiplier", config_.cost_travel_multiplier);
  node->get_parameter(name + ".neutral_cost", config_.neutral_cost);

  node->get_parameter(name + ".w_length", weights_.path_length);
  node->get_parameter(name + ".w_smoothness", weights_.smoothness);
  node->get_parameter(name + ".w_clearance", weights_.clearance);
  node->get_parameter(name + ".w_energy", weights_.energy);
  node->get_parameter(name + ".select_strategy", select_strategy_str_);

  if (select_strategy_str_ == "lexicographic") {
    select_strategy_ = SelectStrategy::LEXICOGRAPHIC;
  } else if (select_strategy_str_ == "knee_point") {
    select_strategy_ = SelectStrategy::KNEE_POINT;
  } else {
    select_strategy_ = SelectStrategy::WEIGHTED_SUM;
  }

  astar_.setConfig(config_);

  RCLCPP_INFO(logger_, "Configured %s with weights: length=%.2f smoothness=%.2f "
    "clearance=%.2f energy=%.2f strategy=%s",
    planner_name_.c_str(),
    weights_.path_length, weights_.smoothness,
    weights_.clearance, weights_.energy,
    select_strategy_str_.c_str());
}

void MoGlobalPlanner::activate() {}
void MoGlobalPlanner::deactivate() {}
void MoGlobalPlanner::cleanup() {}

nav_msgs::msg::Path MoGlobalPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> cancel_checker)
{
  auto * costmap = costmap_ros_->getCostmap();
  astar_.setCostmap(costmap);

  unsigned int sx, sy, gx, gy;
  if (!costmap->worldToMap(start.pose.position.x, start.pose.position.y, sx, sy)) {
    throw nav2_core::StartOutsideMapBounds("Start outside map");
  }
  if (!costmap->worldToMap(goal.pose.position.x, goal.pose.position.y, gx, gy)) {
    throw nav2_core::GoalOutsideMapBounds("Goal outside map");
  }

  unsigned char start_cost = costmap->getCost(sx, sy);
  if (start_cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
    throw nav2_core::StartOccupied("Start occupied");
  }

  double start_yaw = tf2::getYaw(start.pose.orientation);
  astar_.setStartHeading(start_yaw);

  RCLCPP_INFO(logger_, "Planning from (%u,%u) to (%u,%u)", sx, sy, gx, gy);

  auto pareto_paths = astar_.search(sx, sy, gx, gy, weights_);

  RCLCPP_INFO(logger_, "Search found %zu Pareto-optimal paths", pareto_paths.size());

  if (pareto_paths.empty()) {
    throw nav2_core::NoValidPathCouldBeFound("No valid path found");
  }

  return selectPath(pareto_paths, start, goal);
}

nav_msgs::msg::Path MoGlobalPlanner::selectPath(
  const std::vector<std::vector<MoNode>> & pareto_paths,
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  if (pareto_paths.empty()) {
    nav_msgs::msg::Path empty;
    empty.header.frame_id = "map";
    return empty;
  }

  size_t best_idx = 0;
  auto * costmap = costmap_ros_->getCostmap();

  switch (select_strategy_) {
    case SelectStrategy::WEIGHTED_SUM: {
      double best_score = std::numeric_limits<double>::max();
      for (size_t i = 0; i < pareto_paths.size(); ++i) {
        double score = weightedSum(pareto_paths[i].back().g, weights_);
        RCLCPP_INFO(logger_, "  Path %zu: length=%.2f smoothness=%.2f "
          "clearance=%.2f energy=%.2f → score=%.2f",
          i,
          pareto_paths[i].back().g.path_length,
          pareto_paths[i].back().g.smoothness,
          pareto_paths[i].back().g.clearance,
          pareto_paths[i].back().g.energy,
          score);
        if (score < best_score) {
          best_score = score;
          best_idx = i;
        }
      }
      break;
    }
    case SelectStrategy::LEXICOGRAPHIC: {
      for (size_t i = 0; i < pareto_paths.size(); ++i) {
        if (MoNode::lexicographicLess(pareto_paths[i].back(),
                                      pareto_paths[best_idx].back())) {
          best_idx = i;
        }
      }
      break;
    }
    case SelectStrategy::KNEE_POINT: {
      // Normalize costs and find point with max utility trade-off
      double max_l = 0, max_s = 0;
      for (auto & p : pareto_paths) {
        max_l = std::max(max_l, p.back().g.path_length);
        max_s = std::max(max_s, p.back().g.smoothness);
      }
      double best_utility = std::numeric_limits<double>::lowest();
      for (size_t i = 0; i < pareto_paths.size(); ++i) {
        double norm_l = pareto_paths[i].back().g.path_length / std::max(max_l, 1.0);
        double norm_s = pareto_paths[i].back().g.smoothness / std::max(max_s, 1.0);
        double utility = -(norm_l + norm_s);  // simple knee: minimize sum
        if (utility > best_utility) {
          best_utility = utility;
          best_idx = i;
        }
      }
      break;
    }
  }

  RCLCPP_INFO(logger_, "Selected path %zu: length=%.2f smoothness=%.2f",
    best_idx,
    pareto_paths[best_idx].back().g.path_length,
    pareto_paths[best_idx].back().g.smoothness);

  nav_msgs::msg::Path result;
  convertToPath(pareto_paths[best_idx], start, goal, result);
  return result;
}

void MoGlobalPlanner::convertToPath(
  const std::vector<MoNode> & node_path,
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  nav_msgs::msg::Path & path)
{
  auto * costmap = costmap_ros_->getCostmap();
  path.header.frame_id = costmap_ros_->getGlobalFrameID();
  path.header.stamp = rclcpp::Clock().now();
  path.poses.clear();

  // Start pose
  path.poses.push_back(start);

  for (size_t i = 1; i < node_path.size() - 1; ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = path.header.frame_id;
    pose.header.stamp = path.header.stamp;

    double wx, wy;
    costmap->mapToWorld(node_path[i].x, node_path[i].y, wx, wy);
    pose.pose.position.x = wx;
    pose.pose.position.y = wy;
    pose.pose.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 0, 1), node_path[i].theta));

    path.poses.push_back(pose);
  }

  // Goal pose
  path.poses.push_back(goal);
}

}  // namespace mo_global_planner

PLUGINLIB_EXPORT_CLASS(mo_global_planner::MoGlobalPlanner, nav2_core::GlobalPlanner)
