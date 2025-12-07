#pragma once

#include <string>
#include <memory>
#include <vector>

#include "nav2_core/global_planner.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2_ros/buffer.h"

namespace f1tenth_navigation
{

/**
 * @brief Raceline-based global planner for F1TENTH
 * 
 * Loads a pre-computed raceline from CSV file and returns it as the global plan.
 * 
 * CSV FORMAT (F1TENTH Standard):
 *   x, y, yaw
 *   0.0, 0.0, 0.0
 *   1.0, 0.5, 0.1
 *   ...
 * 
 * Compatible with:
 *   - Global Racetrajectory Optimization tools
 *   - Minimum curvature trajectory planners
 *   - Any CSV with x,y,heading format
 */
class RacelinePlanner : public nav2_core::GlobalPlanner
{
public:
  RacelinePlanner() = default;
  ~RacelinePlanner() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override;

private:
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;

  nav_msgs::msg::Path raceline_path_;
  bool raceline_loaded_{false};
  std::string raceline_csv_path_;

  void loadRacelineFromCSV(const std::string & file_path);
};

}  // namespace f1tenth_navigation