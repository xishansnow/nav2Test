/**
 * Test program for SMAC planners on a corridor map.
 *
 * Integrates Nav2's SmacPlanner2D, SmacPlannerHybrid, SmacPlannerLattice
 * and plans a path from (2.5, -3.5) to (37, 2.5) on a corridor costmap.
 *
 * Build: colcon build --packages-select nav2_smac_test
 * Run:   ros2 run nav2_smac_test test_smac_planners
 */

#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_smac_planner/smac_planner_2d.hpp"
#include "nav2_smac_planner/smac_planner_hybrid.hpp"
#include "nav2_smac_planner/smac_planner_lattice.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2/convert.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

// ===========================================================================
// PGM (P5 binary) reader
// ===========================================================================
struct PgmImage {
  unsigned int width = 0;
  unsigned int height = 0;
  unsigned int maxval = 255;
  std::vector<unsigned char> data;
};

bool read_pgm(const std::string & path, PgmImage & pgm) {
  std::ifstream f(path, std::ios::binary);
  if (!f) {
    std::cerr << "Cannot open PGM: " << path << std::endl;
    return false;
  }
  std::string line;
  // Read magic number
  std::getline(f, line);
  if (line != "P5") {
    std::cerr << "Not a binary PGM (P5) file: " << line << std::endl;
    return false;
  }
  // Skip comments
  while (f.peek() == '#') {
    std::getline(f, line);
  }
  // Read width, height
  f >> pgm.width >> pgm.height;
  f >> pgm.maxval;
  f.ignore(1);  // skip the whitespace before binary data
  pgm.data.resize(pgm.width * pgm.height);
  f.read(reinterpret_cast<char *>(pgm.data.data()), pgm.data.size());
  return f.good() || f.eof();
}

// ===========================================================================
// Path utilities
// ===========================================================================
void save_path_csv(const nav_msgs::msg::Path & path, const std::string & filename) {
  std::ofstream f(filename);
  f << "x,y,yaw\n";
  for (const auto & pose : path.poses) {
    double yaw = tf2::getYaw(pose.pose.orientation);
    f << pose.pose.position.x << ","
      << pose.pose.position.y << ","
      << yaw << "\n";
  }
}

void print_path_summary(const std::string & planner_name,
                        const nav_msgs::msg::Path & path,
                        double duration_ms,
                        nav2_costmap_2d::Costmap2D * costmap = nullptr) {
  double path_length = 0.0;
  for (size_t i = 1; i < path.poses.size(); ++i) {
    double dx = path.poses[i].pose.position.x - path.poses[i - 1].pose.position.x;
    double dy = path.poses[i].pose.position.y - path.poses[i - 1].pose.position.y;
    path_length += std::hypot(dx, dy);
  }

  int obstacle_count = 0;
  if (costmap) {
    for (const auto & pose : path.poses) {
      unsigned int mx, my;
      if (costmap->worldToMap(pose.pose.position.x, pose.pose.position.y, mx, my)) {
        if (costmap->getCost(mx, my) >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
          obstacle_count++;
        }
      }
    }
  }

  RCLCPP_INFO(rclcpp::get_logger("test"), "");
  RCLCPP_INFO(rclcpp::get_logger("test"),
    "========== %s ==========", planner_name.c_str());
  RCLCPP_INFO(rclcpp::get_logger("test"), "  Planning time:  %.2f ms", duration_ms);
  RCLCPP_INFO(rclcpp::get_logger("test"), "  Path length:    %.2f m", path_length);
  RCLCPP_INFO(rclcpp::get_logger("test"), "  Number of poses: %zu", path.poses.size());
  if (costmap) {
    RCLCPP_INFO(rclcpp::get_logger("test"), "  On obstacle(>=253): %d (%.1f%%)",
      obstacle_count, path.poses.empty() ? 0.0 : 100.0 * obstacle_count / path.poses.size());
  }
  if (!path.poses.empty()) {
    const auto & first = path.poses.front().pose.position;
    const auto & last = path.poses.back().pose.position;
    RCLCPP_INFO(rclcpp::get_logger("test"),
      "  Start: (%.2f, %.2f) -> Goal: (%.2f, %.2f)", first.x, first.y, last.x, last.y);
  }
}

// ===========================================================================
// main
// ===========================================================================
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto test_logger = rclcpp::get_logger("test");

  // -----------------------------------------------------------------------
  // 1. Read PGM map
  // -----------------------------------------------------------------------
  const std::string BASE_PATH = "/home/xishansnow/uav_planner_ws/nav2Test";
  std::string pgm_path = BASE_PATH + "/maps/test_map.pgm";
  if (argc > 1) {
    pgm_path = argv[1];
  }
  RCLCPP_INFO(test_logger, "Loading map: %s", pgm_path.c_str());
  PgmImage pgm;
  if (!read_pgm(pgm_path, pgm)) {
    RCLCPP_ERROR(test_logger, "Failed to load PGM file");
    rclcpp::shutdown();
    return 1;
  }
  RCLCPP_INFO(test_logger, "Map loaded: %u x %u, maxval=%u",
    pgm.width, pgm.height, pgm.maxval);

  // Map parameters (must match the generator script)
  const double RESOLUTION = 0.05;
  const double ORIGIN_X = 0.0;
  const double ORIGIN_Y = -5.0;

  // Read weights config file if present
  std::map<std::string, double> cfg_weights;
  {
    std::ifstream cfg(BASE_PATH + "/weights.cfg");
    if (cfg.is_open()) {
      std::string line;
      while (std::getline(cfg, line)) {
        auto pos = line.find('=');
        if (pos != std::string::npos) {
          std::string key = line.substr(0, pos);
          double val = std::stod(line.substr(pos + 1));
          cfg_weights[key] = val;
        }
      }
      RCLCPP_INFO(test_logger, "Loaded %zu params from weights.cfg", cfg_weights.size());
    }
  }
  auto cfg_get = [&](const std::string & key, double default_val) -> double {
    auto it = cfg_weights.find(key);
    return (it != cfg_weights.end()) ? it->second : default_val;
  };
  auto cfg_get_bool = [&](const std::string & key, bool default_val) -> bool {
    auto it = cfg_weights.find(key);
    return (it != cfg_weights.end()) ? (it->second > 0.5) : default_val;
  };

  // -----------------------------------------------------------------------
  // 2. Create node and executor
  // -----------------------------------------------------------------------
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    "test_planner_node",
    rclcpp::NodeOptions().append_parameter_override("use_sim_time", false));

  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());

  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(node->get_node_base_interface());

  // -----------------------------------------------------------------------
  // 3. Publish PGM as OccupancyGrid on /map for static_layer
  // -----------------------------------------------------------------------
  auto map_node = std::make_shared<rclcpp::Node>("map_publisher_node");
  executor->add_node(map_node);

  auto map_pub = map_node->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "/map", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());

  {
    nav_msgs::msg::OccupancyGrid grid;
    grid.header.frame_id = "map";
    grid.header.stamp = map_node->now();
    grid.info.resolution = RESOLUTION;
    grid.info.width = pgm.width;
    grid.info.height = pgm.height;
    grid.info.origin.position.x = ORIGIN_X;
    grid.info.origin.position.y = ORIGIN_Y;
    grid.info.origin.orientation.w = 1.0;
    // PGM row 0 = top (standard). OccupancyGrid row 0 = bottom. Flip Y.
    grid.data.resize(pgm.width * pgm.height);
    for (unsigned int row = 0; row < pgm.height; ++row) {
      size_t pgm_off = row * pgm.width;
      size_t grid_off = (pgm.height - 1 - row) * pgm.width;
      for (unsigned int col = 0; col < pgm.width; ++col) {
        unsigned char v = pgm.data[pgm_off + col];
        if (v > 252 && v < 255) {
          grid.data[grid_off + col] = 100;
        } else if (v <= 252) {
          grid.data[grid_off + col] = 0;
        } else {
          grid.data[grid_off + col] = -1;
        }
      }
    }
    map_pub->publish(grid);
    RCLCPP_INFO(test_logger, "Published OccupancyGrid: %ux%u on /map",
      pgm.width, pgm.height);
  }

  // Spin to ensure the transient_local map is stored before subscription
  executor->spin_all(std::chrono::milliseconds(500));

  // -----------------------------------------------------------------------
  // 4. Create Costmap2DROS — static_layer picks up /map via subscription
  // -----------------------------------------------------------------------
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>(
    "costmap", "", "", false);
  executor->add_node(costmap_ros->get_node_base_interface());

  // Helper: declare if not already declared
  auto dec = [&](const std::string & name, const auto & default_val) {
    if (!costmap_ros->has_parameter(name)) {
      costmap_ros->declare_parameter(name, default_val);
    }
  };

  dec("global_frame", std::string("map"));
  dec("robot_base_frame", std::string("base_link"));
  dec("transform_tolerance", 0.5);
  dec("update_frequency", 5.0);
  dec("publish_frequency", 1.0);
  dec("resolution", RESOLUTION);
  dec("rolling_window", false);
  dec("track_unknown_space", false);
  dec("always_send_full_costmap", true);
  dec("robot_radius", 0.3);
  dec("footprint_padding", 0.05);
  dec("width", static_cast<int>(pgm.width));
  dec("height", static_cast<int>(pgm.height));
  dec("origin_x", ORIGIN_X);
  dec("origin_y", ORIGIN_Y);
  dec("map_type", std::string("occupancy"));
  dec("footprint", std::string("[]"));

  // Inflation layer — creates cost gradient around LETHAL cells
  dec("inflation_layer.inflation_radius", 0.55);
  dec("inflation_layer.cost_scaling_factor", 10.0);
  dec("inflation_layer.inflate_unknown", false);
  dec("inflation_layer.inflate_around_unknown", false);

  // Configure — static_layer subscribes to /map
  RCLCPP_INFO(test_logger, "Configuring costmap...");
  auto state_unconf = rclcpp_lifecycle::State(1, "unconfigured");
  auto state_active = rclcpp_lifecycle::State(3, "active");

  CallbackReturn ret = costmap_ros->on_configure(state_unconf);
  if (ret != CallbackReturn::SUCCESS) {
    RCLCPP_ERROR(test_logger, "Costmap configure failed: %d", static_cast<int>(ret));
    rclcpp::shutdown();
    return 1;
  }

  // Poll until static_layer receives the /map message and resizes costmap
  auto * cm = costmap_ros->getCostmap();
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (cm->getSizeInCellsX() != pgm.width &&
         std::chrono::steady_clock::now() < deadline) {
    executor->spin_some(std::chrono::milliseconds(100));
    rclcpp::sleep_for(std::chrono::milliseconds(50));
  }
  if (cm->getSizeInCellsX() != pgm.width) {
    RCLCPP_WARN(test_logger,
      "Costmap still %ux%u after spin — map may not have been received",
      cm->getSizeInCellsX(), cm->getSizeInCellsY());
  }

  // Inject TF so costmap activation passes the transform check
  {
    geometry_msgs::msg::TransformStamped tfs;
    tfs.header.stamp = node->now();
    tfs.header.frame_id = "map";
    tfs.child_frame_id = "base_link";
    tfs.transform.translation.x = 0.0;
    tfs.transform.translation.y = 0.0;
    tfs.transform.translation.z = 0.0;
    tfs.transform.rotation.w = 1.0;
    costmap_ros->getTfBuffer()->setTransform(tfs, "test_node");
  }

  // Activate — starts update thread that combines layers
  RCLCPP_INFO(test_logger, "Activating costmap...");
  auto state_inactive = rclcpp_lifecycle::State(2, "inactive");
  ret = costmap_ros->on_activate(state_inactive);
  if (ret != CallbackReturn::SUCCESS) {
    RCLCPP_WARN(test_logger, "Costmap activate returned: %d (may be ok)", static_cast<int>(ret));
  }

  // Wait for costmap update thread to process the layers
  rclcpp::sleep_for(std::chrono::milliseconds(1000));

  // Costmap stats
  auto * costmap = costmap_ros->getCostmap();
  unsigned int free_c = 0, occ_c = 0, insc_c = 0, infl_c = 0, unk_c = 0;
  for (unsigned int y = 0; y < costmap->getSizeInCellsY(); ++y) {
    for (unsigned int x = 0; x < costmap->getSizeInCellsX(); ++x) {
      unsigned char c = costmap->getCost(x, y);
      if (c == nav2_costmap_2d::FREE_SPACE) free_c++;
      else if (c == nav2_costmap_2d::LETHAL_OBSTACLE) occ_c++;
      else if (c == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) insc_c++;
      else if (c == nav2_costmap_2d::NO_INFORMATION) unk_c++;
      else infl_c++;
    }
  }
  RCLCPP_INFO(test_logger, "Costmap: %ux%u cells, %.3f m/res, origin (%.1f, %.1f)",
    costmap->getSizeInCellsX(), costmap->getSizeInCellsY(),
    costmap->getResolution(), costmap->getOriginX(), costmap->getOriginY());
  RCLCPP_INFO(test_logger,
    "  Free: %u, Inflated(1-252): %u, Inscribed(253): %u, Lethal(254): %u, Unknown(255): %u",
    free_c, infl_c, insc_c, occ_c, unk_c);

  // Export costmap as PGM for accurate Python visualization
  {
    std::ofstream f(BASE_PATH + "/maps/costmap.pgm", std::ios::binary);
    f << "P5\n" << costmap->getSizeInCellsX() << " " << costmap->getSizeInCellsY() << "\n255\n";
    for (unsigned int row = 0; row < costmap->getSizeInCellsY(); ++row) {
      unsigned int cm_row = costmap->getSizeInCellsY() - 1 - row;
      for (unsigned int col = 0; col < costmap->getSizeInCellsX(); ++col) {
        f.put(static_cast<char>(costmap->getCost(col, cm_row)));
      }
    }
    RCLCPP_INFO(test_logger, "  Exported costmap to costmap.pgm");
  }

  // -----------------------------------------------------------------------
  // 5. Declare planner parameters on the parent node
  // -----------------------------------------------------------------------
  // Helper for node params — declare if needed, then force set
  auto ndec = [&](const std::string & name, const auto & default_val) {
    if (!node->has_parameter(name)) {
      node->declare_parameter(name, default_val);
    } else {
      // Override existing value (needed when weights.cfg changes between runs)
      node->set_parameter(rclcpp::Parameter(name, default_val));
    }
  };

  auto declare_common = [&](const std::string & p) {
    ndec(p + ".tolerance", 0.5);
    ndec(p + ".max_iterations", 200000);
    ndec(p + ".max_planning_time", 5.0);
    ndec(p + ".max_on_approach_iterations", 1000);
    ndec(p + ".terminal_checking_interval", 5000);
    ndec(p + ".allow_unknown", true);
    ndec(p + ".smoother.max_time", 2.0);
    ndec(p + ".smoother.w_data", cfg_get(p + ".smoother.w_data", 0.2));
    ndec(p + ".smoother.w_smooth", cfg_get(p + ".smoother.w_smooth", 0.4));
    ndec(p + ".smoother.tolerance", 1.0e-10);
    ndec(p + ".smoother.do_refinement",
      cfg_get_bool(p + ".smoother.do_refinement", false));
    ndec(p + ".smoother.refinement_num", 2);
  };

  // SmacPlanner2D
  declare_common("SmacPlanner2D");
  ndec("SmacPlanner2D.downsample_costmap", false);
  ndec("SmacPlanner2D.downsampling_factor", 1);
  ndec("SmacPlanner2D.cost_travel_multiplier",
    cfg_get("SmacPlanner2D.cost_travel_multiplier", 2.0));
  ndec("SmacPlanner2D.use_final_approach_orientation", false);

  // SmacPlannerHybrid
  declare_common("SmacPlannerHybrid");
  ndec("SmacPlannerHybrid.downsample_costmap", false);
  ndec("SmacPlannerHybrid.downsampling_factor", 1);
  ndec("SmacPlannerHybrid.angle_quantization_bins", 72);
  ndec("SmacPlannerHybrid.lookup_table_size", 20.0);
  ndec("SmacPlannerHybrid.minimum_turning_radius", 0.5);
  ndec("SmacPlannerHybrid.motion_model_for_search", std::string("DUBIN"));
  ndec("SmacPlannerHybrid.analytic_expansion_ratio", 3.5);
  ndec("SmacPlannerHybrid.analytic_expansion_max_length", 3.0);
  ndec("SmacPlannerHybrid.analytic_expansion_max_cost", 200.0);
  ndec("SmacPlannerHybrid.analytic_expansion_max_cost_override", true);
  ndec("SmacPlannerHybrid.retrospective_penalty",
    cfg_get("SmacPlannerHybrid.retrospective_penalty", 0.015));
  ndec("SmacPlannerHybrid.smooth_path",
    cfg_get_bool("SmacPlannerHybrid.smooth_path", false));

  // SmacPlannerLattice
  declare_common("SmacPlannerLattice");
  ndec("SmacPlannerLattice.lookup_table_size", 20.0);
  ndec("SmacPlannerLattice.allow_reverse_expansion", false);
  ndec("SmacPlannerLattice.analytic_expansion_ratio", 3.5);
  ndec("SmacPlannerLattice.analytic_expansion_max_length", 3.0);
  ndec("SmacPlannerLattice.analytic_expansion_max_cost", 200.0);
  ndec("SmacPlannerLattice.analytic_expansion_max_cost_override", true);
  ndec("SmacPlannerLattice.cache_obstacle_heuristic", true);
  ndec("SmacPlannerLattice.change_penalty",
    cfg_get("SmacPlannerLattice.change_penalty", 0.1));
  ndec("SmacPlannerLattice.cost_penalty",
    cfg_get("SmacPlannerLattice.cost_penalty", 2.0));
  ndec("SmacPlannerLattice.non_straight_penalty",
    cfg_get("SmacPlannerLattice.non_straight_penalty", 1.2));
  ndec("SmacPlannerLattice.retrospective_penalty",
    cfg_get("SmacPlannerLattice.retrospective_penalty", 0.015));
  ndec("SmacPlannerLattice.reverse_penalty",
    cfg_get("SmacPlannerLattice.reverse_penalty", 2.0));
  ndec("SmacPlannerLattice.rotation_penalty",
    cfg_get("SmacPlannerLattice.rotation_penalty", 0.5));
  ndec("SmacPlannerLattice.motion_model_for_search", std::string("STATE_LATTICE"));
  ndec("SmacPlannerLattice.grid_resolution", 0.05);
  ndec("SmacPlannerLattice.lattice_filepath",
    std::string("/opt/ros/jazzy/share/nav2_smac_planner/sample_primitives/5cm_resolution/0.5m_turning_radius/ackermann/output.json"));

  // -----------------------------------------------------------------------
  // 6. Start and goal poses
  // -----------------------------------------------------------------------
  geometry_msgs::msg::PoseStamped start;
  start.header.frame_id = "map";
  start.header.stamp = node->now();
  start.pose.position.x = 2.5;
  start.pose.position.y = -3.5;
  start.pose.orientation.w = 1.0;

  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = "map";
  goal.header.stamp = node->now();
  goal.pose.position.x = 37.0;
  goal.pose.position.y = 2.5;
  goal.pose.orientation.w = 1.0;

  auto cancel_checker = []() { return false; };

  // Check start/goal costs
  unsigned int sx, sy, gx, gy;
  if (costmap->worldToMap(start.pose.position.x, start.pose.position.y, sx, sy)) {
    RCLCPP_INFO(test_logger, "Start (%.1f, %.1f) -> cell (%u, %u), cost=%u",
      start.pose.position.x, start.pose.position.y, sx, sy, costmap->getCost(sx, sy));
  }
  if (costmap->worldToMap(goal.pose.position.x, goal.pose.position.y, gx, gy)) {
    RCLCPP_INFO(test_logger, "Goal  (%.1f, %.1f) -> cell (%u, %u), cost=%u",
      goal.pose.position.x, goal.pose.position.y, gx, gy, costmap->getCost(gx, gy));
  }

  // -----------------------------------------------------------------------
  // 7. Test each planner
  // -----------------------------------------------------------------------
  auto test_planner = [&](const std::string & name,
                          std::unique_ptr<nav2_core::GlobalPlanner> planner,
                          nav_msgs::msg::Path & result_path,
                          double & planning_time_ms) -> bool {
    RCLCPP_INFO(test_logger, "--- Configuring %s ---", name.c_str());
    planner->configure(node->weak_from_this(), name, tf_buffer, costmap_ros);

    RCLCPP_INFO(test_logger, "Activating %s...", name.c_str());
    planner->activate();

    RCLCPP_INFO(test_logger, "Planning with %s...", name.c_str());
    auto t0 = std::chrono::high_resolution_clock::now();
    result_path = planner->createPlan(start, goal, cancel_checker);
    auto t1 = std::chrono::high_resolution_clock::now();
    planning_time_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    print_path_summary(name, result_path, planning_time_ms, costmap);

    planner->deactivate();
    planner->cleanup();
    RCLCPP_INFO(test_logger, "%s done.", name.c_str());
    return true;
  };

  // Run planners sequentially
  nav_msgs::msg::Path path_2d, path_hybrid, path_lattice;
  double time_2d = 0, time_hybrid = 0, time_lattice = 0;

  test_planner("SmacPlanner2D",
    std::make_unique<nav2_smac_planner::SmacPlanner2D>(), path_2d, time_2d);
  if (!path_2d.poses.empty()) save_path_csv(path_2d, BASE_PATH + "/path_smac_2d.csv");

  test_planner("SmacPlannerLattice",
    std::make_unique<nav2_smac_planner::SmacPlannerLattice>(), path_lattice, time_lattice);
  if (!path_lattice.poses.empty()) save_path_csv(path_lattice, BASE_PATH + "/path_smac_lattice.csv");

  test_planner("SmacPlannerHybrid",
    std::make_unique<nav2_smac_planner::SmacPlannerHybrid>(), path_hybrid, time_hybrid);
  if (!path_hybrid.poses.empty()) save_path_csv(path_hybrid, BASE_PATH + "/path_smac_hybrid.csv");

  // -----------------------------------------------------------------------
  // 8. Summary
  // -----------------------------------------------------------------------
  RCLCPP_INFO(test_logger, "");
  RCLCPP_INFO(test_logger, "==================== SUMMARY ====================");
  RCLCPP_INFO(test_logger, "%-20s | %7s | %8s | %5s |",
    "Planner", "Success", "Time(ms)", "Poses");
  RCLCPP_INFO(test_logger, "%-20s-+-%7s-+-%8s-+-%5s-|",
    "--------------------", "-------", "--------", "-----");

  auto row = [](const std::string & n, bool ok, double t, size_t c) {
    RCLCPP_INFO(rclcpp::get_logger("test"),
      "%-20s | %-7s | %8.2f | %5zu |",
      n.c_str(), ok ? "OK" : "FAIL", t, c);
  };
  row("SmacPlanner2D", !path_2d.poses.empty(), time_2d, path_2d.poses.size());
  row("SmacPlannerHybrid", !path_hybrid.poses.empty(), time_hybrid, path_hybrid.poses.size());
  row("SmacPlannerLattice", !path_lattice.poses.empty(), time_lattice, path_lattice.poses.size());
  RCLCPP_INFO(test_logger, "==================================================");

  // Destroy ROS objects before shutdown to avoid class_loader warnings
  costmap_ros.reset();
  node.reset();
  map_node.reset();
  executor.reset();

  rclcpp::shutdown();

  return (path_2d.poses.empty() || path_hybrid.poses.empty() || path_lattice.poses.empty()) ? 1 : 0;
}
