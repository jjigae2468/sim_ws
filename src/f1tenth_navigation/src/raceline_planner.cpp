#include "f1tenth_navigation/raceline_planner.hpp"

#include <fstream>
#include <sstream>
#include <vector>
#include <cmath>

#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace f1tenth_navigation
{

void RacelinePlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;

  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("Failed to lock parent node");
  }

  // Get raceline CSV path from parameter
  node->declare_parameter(name_ + ".raceline_csv", std::string(""));
  node->get_parameter(name_ + ".raceline_csv", raceline_csv_path_);

  if (raceline_csv_path_.empty()) {
    RCLCPP_WARN(node->get_logger(),
      "RacelinePlanner: raceline_csv parameter empty. Will use straight-line fallback.");
    raceline_loaded_ = false;
  } else {
    loadRacelineFromCSV(raceline_csv_path_);
  }

  RCLCPP_INFO(node->get_logger(),
    "RacelinePlanner configured (CSV: %s)", raceline_csv_path_.c_str());
}

void RacelinePlanner::cleanup()
{
  auto node = node_.lock();
  if (node) {
    RCLCPP_INFO(node->get_logger(), "RacelinePlanner cleanup");
  }
  raceline_path_.poses.clear();
  raceline_loaded_ = false;
}

void RacelinePlanner::activate()
{
  auto node = node_.lock();
  if (node) {
    RCLCPP_INFO(node->get_logger(), "RacelinePlanner activate");
  }
}

void RacelinePlanner::deactivate()
{
  auto node = node_.lock();
  if (node) {
    RCLCPP_INFO(node->get_logger(), "RacelinePlanner deactivate");
  }
}

nav_msgs::msg::Path RacelinePlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  nav_msgs::msg::Path path;

  auto node = node_.lock();
  if (!node) {
    return path;
  }

  std::string global_frame = costmap_ros_ ?
    costmap_ros_->getGlobalFrameID() : "map";
  path.header.frame_id = global_frame;
  path.header.stamp = node->now();

  if (raceline_loaded_ && !raceline_path_.poses.empty()) {
    path = raceline_path_;
    path.header.stamp = node->now();
    RCLCPP_DEBUG(node->get_logger(),
      "Returning raceline with %zu poses", path.poses.size());
    return path;
  }

  // Fallback: straight line from start to goal
  RCLCPP_WARN(node->get_logger(),
    "Raceline not loaded. Using straight-line fallback.");

  constexpr int N = 50;
  for (int i = 0; i <= N; ++i) {
    double t = static_cast<double>(i) / static_cast<double>(N);

    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x =
      start.pose.position.x + t * (goal.pose.position.x - start.pose.position.x);
    pose.pose.position.y =
      start.pose.position.y + t * (goal.pose.position.y - start.pose.position.y);
    pose.pose.position.z = 0.0;
    pose.pose.orientation = start.pose.orientation;

    path.poses.push_back(pose);
  }

  return path;
}

void RacelinePlanner::loadRacelineFromCSV(const std::string & file_path)
{
  auto node = node_.lock();
  if (!node) {
    return;
  }

  raceline_path_.poses.clear();
  raceline_path_.header.frame_id = "map";
  raceline_path_.header.stamp = node->now();

  std::ifstream file(file_path);
  if (!file.is_open()) {
    RCLCPP_ERROR(node->get_logger(),
      "Failed to open raceline CSV: %s", file_path.c_str());
    raceline_loaded_ = false;
    return;
  }

  RCLCPP_INFO(node->get_logger(), "Loading raceline from: %s", file_path.c_str());

  std::string line;
  int line_num = 0;
  while (std::getline(file, line)) {
    line_num++;
    
    // Skip empty lines and comments
    if (line.empty() || line[0] == '#') {
      continue;
    }

    std::stringstream ss(line);
    std::string token;
    std::vector<double> values;
    
    // Parse CSV values
    while (std::getline(ss, token, ',')) {
      try {
        // Trim whitespace
        token.erase(0, token.find_first_not_of(" \t\r\n"));
        token.erase(token.find_last_not_of(" \t\r\n") + 1);
        
        values.push_back(std::stod(token));
      } catch (...) {
        RCLCPP_WARN(node->get_logger(), 
          "Skipping invalid line %d: %s", line_num, line.c_str());
        values.clear();
        break;
      }
    }

    // Need at least x,y coordinates
    if (values.size() < 2) {
      continue;
    }

    double x = values[0];
    double y = values[1];
    double yaw = (values.size() >= 3) ? values[2] : 0.0;

    geometry_msgs::msg::PoseStamped pose;
    pose.header = raceline_path_.header;
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.position.z = 0.0;

    // Convert yaw to quaternion (rotation around z-axis)
    pose.pose.orientation.x = 0.0;
    pose.pose.orientation.y = 0.0;
    pose.pose.orientation.z = std::sin(yaw * 0.5);
    pose.pose.orientation.w = std::cos(yaw * 0.5);

    raceline_path_.poses.push_back(pose);
  }

  file.close();

  raceline_loaded_ = !raceline_path_.poses.empty();

  if (raceline_loaded_) {
    RCLCPP_INFO(node->get_logger(),
      "✅ Successfully loaded %zu raceline waypoints from %s",
      raceline_path_.poses.size(), file_path.c_str());
  } else {
    RCLCPP_WARN(node->get_logger(),
      "⚠️  No valid poses in raceline CSV: %s", file_path.c_str());
  }
}

}  // namespace f1tenth_navigation

PLUGINLIB_EXPORT_CLASS(
  f1tenth_navigation::RacelinePlanner,
  nav2_core::GlobalPlanner)