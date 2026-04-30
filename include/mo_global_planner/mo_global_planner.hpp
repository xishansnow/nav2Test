#ifndef MO_GLOBAL_PLANNER__MO_GLOBAL_PLANNER_HPP_
#define MO_GLOBAL_PLANNER__MO_GLOBAL_PLANNER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2_ros/buffer.h"
#include "rclcpp/rclcpp.hpp"

#include "mo_global_planner/mo_astar.hpp"

namespace mo_global_planner
{

class MoGlobalPlanner : public nav2_core::GlobalPlanner
{
public:
  MoGlobalPlanner() = default;
  ~MoGlobalPlanner() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void activate() override;
  void deactivate() override;
  void cleanup() override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker) override;

private:
  MoAStar astar_;
  MoAStarConfig config_;
  CostVector weights_;

  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::Logger logger_{rclcpp::get_logger("MoGlobalPlanner")};
  std::string planner_name_;

  // Selection strategy for Pareto front
  enum class SelectStrategy { WEIGHTED_SUM, LEXICOGRAPHIC, KNEE_POINT };
  SelectStrategy select_strategy_{SelectStrategy::WEIGHTED_SUM};

  std::string select_strategy_str_;

  nav_msgs::msg::Path selectPath(
    const std::vector<std::vector<MoNode>> & pareto_paths,
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal);

  void convertToPath(
    const std::vector<MoNode> & node_path,
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    nav_msgs::msg::Path & path);
};

}  // namespace mo_global_planner

#endif  // MO_GLOBAL_PLANNER__MO_GLOBAL_PLANNER_HPP_
