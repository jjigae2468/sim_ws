#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <f110_msgs/msg/obstacle.hpp>
#include <f110_msgs/msg/obstacle_array.hpp>

#include <vector>
#include <cmath>
#include <limits>

/**
 * @brief Obstacle detector node: clusters LaserScan points into obstacles
 * 
 * Subscribes: /scan (sensor_msgs/LaserScan)
 * Publishes: /perception/obstacles (f110_msgs/ObstacleArray)
 */
class ObstacleDetectorNode : public rclcpp::Node
{
public:
  ObstacleDetectorNode() : Node("obstacle_detector")
  {
    // Parameters
    this->declare_parameter("scan_topic", "/scan");
    this->declare_parameter("output_topic", "/perception/obstacles");
    this->declare_parameter("max_range", 10.0);
    this->declare_parameter("cluster_angle_deg", 2.0);
    this->declare_parameter("min_cluster_size", 3);

    scan_topic_ = this->get_parameter("scan_topic").as_string();
    output_topic_ = this->get_parameter("output_topic").as_string();
    max_range_ = this->get_parameter("max_range").as_double();
    cluster_angle_deg_ = this->get_parameter("cluster_angle_deg").as_double();
    min_cluster_size_ = this->get_parameter("min_cluster_size").as_int();

    // Publishers and subscribers
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, 10,
      std::bind(&ObstacleDetectorNode::scanCallback, this, std::placeholders::_1));

    obstacles_pub_ = this->create_publisher<f110_msgs::msg::ObstacleArray>(
      output_topic_, 10);

    RCLCPP_INFO(this->get_logger(), 
      "ObstacleDetector: %s -> %s (max_range=%.1fm, cluster_angle=%.1fdeg)",
      scan_topic_.c_str(), output_topic_.c_str(), max_range_, cluster_angle_deg_);
  }

private:
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    std::vector<std::vector<std::pair<double, double>>> clusters;
    std::vector<std::pair<double, double>> current_cluster;

    double angle = msg->angle_min;
    double prev_angle = 0.0;
    bool has_prev = false;
    double cluster_angle_rad = cluster_angle_deg_ * M_PI / 180.0;

    // Cluster points by angle difference
    for (size_t i = 0; i < msg->ranges.size(); ++i) {
      float r = msg->ranges[i];

      // Check if point is valid
      bool valid = std::isfinite(r) && r > 0.0f && r < static_cast<float>(max_range_);

      if (!valid) {
        if (!current_cluster.empty()) {
          clusters.push_back(current_cluster);
          current_cluster.clear();
        }
        angle += msg->angle_increment;
        continue;
      }

      // Convert to Cartesian
      double x = static_cast<double>(r) * std::cos(angle);
      double y = static_cast<double>(r) * std::sin(angle);

      // Check if new cluster needed
      if (!current_cluster.empty() && has_prev) {
        double angle_diff = std::abs(angle - prev_angle);
        if (angle_diff > cluster_angle_rad) {
          clusters.push_back(current_cluster);
          current_cluster.clear();
        }
      }

      current_cluster.emplace_back(x, y);
      prev_angle = angle;
      has_prev = true;
      angle += msg->angle_increment;
    }

    if (!current_cluster.empty()) {
      clusters.push_back(current_cluster);
    }

    publishObstacles(clusters, msg->header.stamp);
  }

  void publishObstacles(
    const std::vector<std::vector<std::pair<double, double>>> & clusters,
    const rclcpp::Time & stamp)
  {
    f110_msgs::msg::ObstacleArray array_msg;
    array_msg.header.stamp = stamp;
    array_msg.header.frame_id = "base_link";

    int32_t id = 0;
    for (const auto & cluster : clusters) {
      if (static_cast<int>(cluster.size()) < min_cluster_size_) {
        continue;
      }

      double x_sum = 0.0, y_sum = 0.0;
      double x_min = std::numeric_limits<double>::infinity();
      double x_max = -std::numeric_limits<double>::infinity();
      double y_min = std::numeric_limits<double>::infinity();
      double y_max = -std::numeric_limits<double>::infinity();

      for (const auto & [x, y] : cluster) {
        x_sum += x;
        y_sum += y;
        x_min = std::min(x_min, x);
        x_max = std::max(x_max, x);
        y_min = std::min(y_min, y);
        y_max = std::max(y_max, y);
      }

      double count = static_cast<double>(cluster.size());

      f110_msgs::msg::Obstacle obs;
      obs.id = id++;
      obs.size = static_cast<float>(count);
      obs.s_center = static_cast<float>(x_sum / count);  // Forward distance
      obs.d_center = static_cast<float>(y_sum / count);  // Lateral distance
      obs.s_start = static_cast<float>(x_min);
      obs.s_end = static_cast<float>(x_max);
      obs.d_right = static_cast<float>(y_min);
      obs.d_left = static_cast<float>(y_max);
      obs.vs = 0.0f;
      obs.vd = 0.0f;
      obs.is_static = true;
      obs.is_actually_a_gap = false;
      obs.is_visible = true;

      array_msg.obstacles.push_back(obs);
    }

    obstacles_pub_->publish(array_msg);
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<f110_msgs::msg::ObstacleArray>::SharedPtr obstacles_pub_;

  std::string scan_topic_;
  std::string output_topic_;
  double max_range_;
  double cluster_angle_deg_;
  int min_cluster_size_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ObstacleDetectorNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}