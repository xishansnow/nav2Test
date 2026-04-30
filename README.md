# nav2_smac_test

集成 Nav2 中 SmacPlanner2D、SmacPlannerHybrid、SmacPlannerLattice 三种规划器，在 corridor_map 代价地图上完成 `(2.5, -3.5) → (37, 2.5)` 的全局路径规划测试。

## 项目结构

```
nav2Test/
├── CMakeLists.txt                  # 构建配置
├── package.xml                     # ROS2 包描述 (ament_cmake)
├── README.md                       # 本文件
├── config/
│   ├── costmap_params.yaml         # Costmap2DROS 参数参考
│   └── smac_planner_params.yaml    # 三种 SMAC 规划器参数参考
├── maps/
│   ├── corridor_map.pgm            # 走廊代价地图 (840×320, 0.05 m/cell)
│   ├── corridor_map.yaml           # 走廊地图元数据
│   ├── corridor_meta.json          # 走廊地图元数据 (JSON)
│   ├── test_map.pgm                # 备选测试地图 (799×199)
│   └── test_map.yaml               # 备选地图元数据
├── scripts/
│   ├── generate_corridor_map.py    # 生成自定义走廊 PGM 地图
│   └── plot_paths.py              # 在地图上可视化规划路径
├── path_smac_2d.csv                # SmacPlanner2D 路径输出
├── path_smac_hybrid.csv            # SmacPlannerHybrid 路径输出
├── path_smac_lattice.csv           # SmacPlannerLattice 路径输出
└── src/
    └── test_smac_planners.cpp      # 主测试程序
```

## 依赖

本程序依赖 ROS2 Jazzy 及以下 Nav2 包：

| 依赖 | 用途 |
|------|------|
| `rclcpp` / `rclcpp_lifecycle` | ROS2 节点与生命周期管理 |
| `nav2_core` | GlobalPlanner 抽象接口 |
| `nav2_costmap_2d` | Costmap2DROS 代价地图封装 |
| `nav2_smac_planner` | SmacPlanner2D / Hybrid / Lattice 实现 |
| `nav2_util` | LifecycleNode 辅助工具 |
| `tf2` / `tf2_ros` / `tf2_geometry_msgs` | TF 坐标变换 |
| `pluginlib` | 插件加载 |

### 安装依赖

```bash
sudo apt-get install -y \
  ros-jazzy-nav2-smac-planner \
  ros-jazzy-nav2-costmap-2d \
  ros-jazzy-nav2-core \
  ros-jazzy-nav2-util \
  ros-jazzy-nav2-msgs
```

## 构建

```bash
cd /home/xishansnow/uav_planner_ws
source /opt/ros/jazzy/setup.sh
colcon build --packages-select nav2_smac_test --symlink-install
```

## 运行

```bash
source /home/xishansnow/uav_planner_ws/install/setup.sh & ros2 run nav2_smac_test test_smac_planners
```

可指定其他 PGM 地图：

```bash
ros2 run nav2_smac_test test_smac_planners /path/to/other_map.pgm
```

## 输出

### 控制台输出示例

```
[INFO] [test]: Loading map: .../corridor_map.pgm
[INFO] [test]: Map loaded: 840 x 320, maxval=255
[INFO] [test]: Costmap: 840x320 cells, 0.050 m/res, origin (-2.0, -8.0)
[INFO] [test]:   Free: 239673, Occupied: 29127, Unknown: 0
[INFO] [test]: Start (2.5, -3.5) -> cell (90, 90), cost=0
[INFO] [test]: Goal  (37.0, 2.5) -> cell (780, 210), cost=0

========== SmacPlanner2D ==========
  Planning time:  57.35 ms
  Path length:    35.61 m
  Number of poses: 685
  Start: (2.50, -3.50) -> Goal: (36.70, 2.40)

========== SmacPlannerLattice ==========
  Planning time:  32.74 ms
  Path length:    36.26 m
  Number of poses: 747
  Start: (2.50, -3.50) -> Goal: (37.00, 2.50)

========== SmacPlannerHybrid ==========
  Planning time:  10.83 ms
  Path length:    35.86 m
  Number of poses: 421
  Start: (2.50, -3.50) -> Goal: (37.00, 2.50)

==================== SUMMARY ====================
Planner              | Success | Time(ms) | Poses |
---------------------+---------+----------+-------|
SmacPlanner2D        | OK      |    57.35 |   685 |
SmacPlannerHybrid    | OK      |    10.83 |   421 |
SmacPlannerLattice   | OK      |    32.74 |   747 |
==================================================
```

### CSV 路径文件

每次规划完成后，路径位姿会自动保存到工程根目录：

| 文件 | 内容 |
|------|------|
| `path_smac_2d.csv` | SmacPlanner2D 路径 (x, y, yaw) |
| `path_smac_hybrid.csv` | SmacPlannerHybrid 路径 (x, y, yaw) |
| `path_smac_lattice.csv` | SmacPlannerLattice 路径 (x, y, yaw) |

### 可视化

运行可视化脚本在地图上叠加三条规划路径：

```bash
python3 scripts/plot_paths.py
```

输出图片: `smac_planners_corridor_map.png`

## 地图说明

走廊代价地图由 `scripts/generate_corridor_map.py` 生成：

- **尺寸**: 840×320 像素 (42m × 16m)
- **分辨率**: 0.05 m/cell
- **原点**: (−2.0, −8.0)，覆盖世界坐标 x∈[−2, 40], y∈[−8, 8]
- **结构**: 外围墙壁 + 内部障碍物形成走廊通道
- **起点世界坐标**: (2.5, −3.5) → 地图坐标 (90, 90)
- **终点世界坐标**: (37, 2.5) → 地图坐标 (780, 210)

## 三种规划器说明

| 规划器 | 运动模型 | 特点 |
|--------|----------|------|
| **SmacPlanner2D** | 2D (4-连通/8-连通) | 经典 A\* 搜索，路径点密集，适合全向移动机器人 |
| **SmacPlannerHybrid** | Dubin / Reeds-Shepp | 混合 A\*，考虑转向半径约束，适合阿克曼/差速机器人 |
| **SmacPlannerLattice** | State Lattice (预计算基元) | 基于运动基元的格搜索，支持复杂运动学约束，需要 lattice JSON 文件 |

## 关键参数

| 参数 | 值 | 说明 |
|------|-----|------|
| `tolerance` | 0.5m | 目标点容差 |
| `max_iterations` | 200000 | 最大搜索迭代次数 |
| `max_planning_time` | 5.0s | 最大规划时间 |
| `allow_unknown` | true | 允许在未知区域规划 |
| `minimum_turning_radius` | 0.5m | Hybrid 最小转弯半径 |
| `angle_quantization_bins` | 72 | Hybrid 角度量化数 (5°/bin) |
| `lattice_filepath` | sample_primitives/... | Lattice 运动基元文件 |

## Cost 值语义

整条链路的 cost 值转换：

```
PGM 文件                  OccupancyGrid              Costmap
 value                     value                     cost
 ─────────────────────────────────────────────────────────────
 0 (黑, free)       →      0 (OCC_GRID_FREE)      →    0 (FREE_SPACE)
 1~252               →      0                       →    0 (FREE_SPACE)
 253 (INSCRIBED)     →    100 (OCC_GRID_OCCUPIED)   →  254 (LETHAL_OBSTACLE)
 254 (白, lethal)    →    100                       →  254 (LETHAL_OBSTACLE)
 255 (unknown)       →     -1 (OCC_GRID_UNKNOWN)    →  255 (NO_INFORMATION)
```

### costmap 完整取值范围 (`nav2_costmap_2d::cost_values.hpp`)

| 值 | 常量 | 含义 |
|---|---|---|
| **0** | FREE_SPACE | 完全自由，零代价可通过 |
| 1~252 | — | 膨胀代价/罚分梯度，代价递增 |
| **253** | INSCRIBED_INFLATED_OBSTACLE | 机器人内切圆碰撞区，**不可通过** |
| **254** | LETHAL_OBSTACLE | 致命障碍物，**绝对不可通过** |
| **255** | NO_INFORMATION | 未知，`allow_unknown` 控制是否可通过 |

### 不可通过判断

规划器展开邻居节点时，`isNodeValid()` 调用 `GridCollisionChecker::inCollision()`，对 footprint 覆盖的所有 costmap 格子检查：

```
cost >= INSCRIBED_INFLATED_OBSTACLE (253)  →  不可通过
cost == NO_INFORMATION (255)               →  allow_unknown 控制
```

## A* 目标函数

A* 搜索使用标准形式：**f(n) = g(n) + h(n)**，三种规划器各有不同。

**A* 不支持多目标优化。** 所有罚分项（转向、旋转、回溯等）通过加权求和折叠为 `g(n)` 内部的单一标量，不存在 Pareto 前沿。如需真正的多目标优化需使用 MOA* 或约束 A* 变体。

### g(n) — 从起点到节点 n 的累积代价

**SmacPlanner2D (Node2D):**

```
Δg = cost_travel_multiplier × (cost_child + cost_parent) / 2.0 × distance
```

- `cost_child` / `cost_parent`：costmap 中两个格子的代价（0 ~ 252）
- `distance`：格子中心间的欧氏距离（四连通 0.05 m / 八连通 0.071 m）
- `cost_travel_multiplier`：**2.0**

**SmacPlannerHybrid (NodeHybrid) / SmacPlannerLattice (NodeLattice):**

```
Δg = travel_costs[motion_primitive]
```

- 基于预计算的运动原语代价，包含平移和旋转分量
- `travel_cost = cost_travel_multiplier × avg_costmap_cost × primitive_arc_length`

额外罚分（仅 Hybrid / Lattice）：

| 参数 | 值 | 作用 |
|---|---|---|
| `retrospective_penalty` | 0.015 | 惩罚重访已探索节点 |
| `change_penalty` | 0.1 | Lattice: 惩罚方向切换 |
| `rotation_penalty` | 0.5 | Lattice: 惩罚旋转分量 |
| `non_straight_penalty` | 1.2 | Lattice: 惩罚非直行 |
| `cost_penalty` | 2.0 | Lattice: 通用代价乘数 |

### h(n) — 节点 n 到目标的启发式估计

**SmacPlanner2D:**

```
h = cost_travel_multiplier × neutral_cost × Euclidean_distance
```

- 简单欧氏距离 × 最小单位代价，保证可采纳性（admissible）

**SmacPlannerHybrid / SmacPlannerLattice:**

```
h = SE2_distance_heuristic + obstacle_heuristic
```

- **SE2 距离启发式**：考虑 (x, y, θ) 三自由度，通过预计算 lookup table 加速
  - Hybrid 使用 Dubin 路径长度（考虑最小转弯半径 0.5 m）
  - Lattice 使用状态格约束距离（基于 `lattice_filepath` 指定的原语文件）
- **障碍物启发式**（`cache_obstacle_heuristic: true` 时启用）：基于预计算的障碍物距离场，提升窄通道中的搜索效率

## 膨胀层配置

```cpp
inflation_layer.inflation_radius: 0.55
inflation_layer.cost_scaling_factor: 10.0
inflation_layer.inflate_unknown: false
```

膨胀效果（test_map 示例）：

| cost 范围 | 格子数 | 说明 |
|---|---|---|
| FREE (0) | 65,254 | 完全自由 |
| INFLATED (1-252) | 47,106 | 代价梯度，可通过 |
| INSCRIBED (253) | 11,574 | 不可通过的保护带 |
| LETHAL (254) | 35,067 | 原始障碍物 |

## 多目标优化 GlobalPlanner 设计

基于 Nav2 `nav2_core::GlobalPlanner` 插件接口，实现多目标 A* 搜索。

### 架构概览

```
nav2_behavior_tree
    └── ComputePathToPose
        └── MoGlobalPlanner (nav2_core::GlobalPlanner 插件)
            ├── MoAStar (多目标 A* 搜索)
            │   └── MoNode (代价向量 + Pareto 支配)
            ├── Costmap2DROS (代价地图)
            └── ParetoSelector (后处理：从前沿选一条路径)
```

### 核心数据结构

**MoNode** — 每个搜索节点存储代价向量而非标量：

```cpp
struct CostVector {
    double path_length;     // 累积路径长度 (m)
    double smoothness;      // 累积曲率代价
    double clearance;       // 累积越障裕度 (越大越好)
    double energy;          // 累积能耗
};

struct MoNode {
    uint64_t index;                    // 格子索引
    CostVector g;                      // 从起点累积的代价向量
    CostVector h;                      // 到目标的启发式向量
    MoNode * parent;
    // 支配关系：this ≺ other 当且仅当 this 在所有目标上 ≤ other 且至少一个严格 <
    bool dominates(const MoNode & other) const;
};
```

### Pareto 支配与 Open List

标准 A* 用一个标量 `f = g + h` 排序，多目标 A* 改为 **Pareto 支配**：

- 节点 A **支配** 节点 B ⇔ A 在每个目标上都不差于 B，且至少一个目标严格优于 B
- Open list 维护非支配前沿：插入新节点时，移除所有被新节点支配的节点；如果新节点被现有节点支配，则丢弃
- 多个 f-等价的最优节点可同时存在于 open list 中

```cpp
// Pareto-based open list insertion
void MoAStar::addNode(MoNodePtr node) {
    // 1. 移除 open list 中被 node 支配的节点
    open_list_.erase(
        std::remove_if(open_list_.begin(), open_list_.end(),
            [&](auto & other) { return node->dominates(*other); }),
        open_list_.end());
    // 2. 如果 node 被任何已有节点支配，跳过
    if (std::any_of(open_list_.begin(), open_list_.end(),
            [&](auto & other) { return other->dominates(*node); })) {
        return;
    }
    open_list_.push_back(node);
}
```

### 目标函数设计

预定义 4 个目标维度，可通过参数启用/禁用：

| 目标 | 方向 | 计算方式 |
|---|---|---|
| `path_length` | min | 格子间欧氏距离累积 |
| `smoothness` | min | 相邻段转角变化量累积，`∑|Δθ|` |
| `clearance` | max (转 min) | `∑ max(0, inflation_radius - dist_to_obstacle)` |
| `energy` | min | 结合距离与转角的能耗模型 |

**g(n) 递推：**

```cpp
CostVector computeG(const MoNode & parent, const MoNode & child) {
    double dist = euclidean(parent, child);
    unsigned char cost = costmap_->getCost(child.x, child.y);
    double clearance_term = std::max(0.0, inflation_radius_ - dist_to_nearest_obstacle(child));

    return {
        parent.g.path_length + dist,
        parent.g.smoothness + fabs(child.theta - parent.theta),
        parent.g.clearance + clearance_term,
        parent.g.energy + dist * (1.0 + cost / 254.0) + fabs(child.theta - parent.theta) * 0.5
    };
}
```

**h(n) 启发式：**

每个目标独立计算启发式（均基于欧氏距离到目标）：

```cpp
CostVector computeH(const MoNode & node, const Coordinates & goal) {
    double d = euclidean(node, goal);
    return {
        d,           // 路径长度下界
        0.0,         // 平滑度下界 (可达 0)
        0.0,         // clearance 下界
        d            // 能耗下界
    };
}
```

每个 h 分量必须 ≤ 真实代价（admissible），保证不丢 Pareto 最优解。

### 后处理：从 Pareto 前沿选择最终路径

搜索结束时 open list 中可能有多个 Pareto 最优节点到达目标。需要选择一个交给 Nav2：

```cpp
nav_msgs::msg::Path selectPath(
    const std::vector<MoNodePtr> & pareto_front)
{
    // 策略 1: 加权和 (用户可通过参数调权重)
    // score = w1*length + w2*smoothness - w3*clearance + w4*energy

    // 策略 2: lexicographic (按优先级字典序)
    // 先按 path_length 选最短的若干条，再从中选最平滑的

    // 策略 3: knee point (曲率最大点)
    // 在 Pareto 前沿上选"再优化一个目标会大幅牺牲另一个"的拐点
}
```

### Nav2 插件注册

```cpp
#include "nav2_core/global_planner.hpp"
#include "pluginlib/class_list_macros.hpp"

class MoGlobalPlanner : public nav2_core::GlobalPlanner {
public:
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
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
    // 目标权重 (ROS 参数)
    double w_length_, w_smoothness_, w_clearance_, w_energy_;
};

PLUGINLIB_EXPORT_CLASS(MoGlobalPlanner, nav2_core::GlobalPlanner)
```

插件描述文件 `plugins.xml`：

```xml
<library path="mo_global_planner">
  <class type="MoGlobalPlanner" base_class_type="nav2_core::GlobalPlanner">
    <description>Multi-Objective A* Global Planner</description>
  </class>
</library>
```

行为树中启用：

```xml
<ComputePathToPose goal="{goal}" path="{path}" planner_id="MoGlobalPlanner"/>
```

### 性能考量

| 问题 | 对策 |
|---|---|
| Pareto 前沿膨胀 | 对连续型目标用 ε-dominance（每维分桶），限制前沿大小 |
| h 向量可采纳性 | 每个 h 分量独立计算下界，不可高估 |
| 搜索空间爆炸 | 只在必要处使用多目标；2-objective 前沿通常可管理，4-objective 需 ε-dominance 或截断 |
| 实时性 | `max_iterations` + `max_planning_time` 硬截断，返回当前前沿最优 |

## 实现要点

1. **Costmap 加载**: 通过 `OccupancyGrid` 发布到 `/map` 话题，`static_layer` 订阅接收，避免手动注入数据被 layer update 覆盖
2. **TF 注入**: 通过 `Costmap2DROS::getTfBuffer()->setTransform()` 直接注入 `map → base_link` 变换
3. **可视化**: C++ 直接导出 costmap PGM + 路径叠加 PPM，使用 C++ `worldToMap` 标定路径格子，消除 Python/C++ 浮点精度偏差
4. **Cost 值判定**: PGM 0-252 → free, 253-254 → occupied, 255 → unknown；OccupancyGrid 仅存储 0/100/-1，膨胀代价由 inflation_layer 在 costmap 侧生成
