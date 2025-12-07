#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <f110_msgs/msg/obstacle_array.hpp>

/**
 * @brief Tracking node: converts ObstacleArray to PointCloud2 for Nav2 costmap
 * 
 * Subscribes: /perception/obstacles (f110_msgs/ObstacleArray)
 * Publishes: /obstacle_points (sensor_msgs/PointCloud2)
 */
class TrackingNode : public rclcpp::Node
{
public:
  TrackingNode() : Node("tracking_node")
  {
    // Parameters
    this->declare_parameter("input_topic", "/perception/obstacles");
    this->declare_parameter("output_topic", "/obstacle_points");

    input_topic_ = this->get_parameter("input_topic").as_string();
    output_topic_ = this->get_parameter("output_topic").as_string();

    // Publishers and subscribers
    obs_sub_ = this->create_subscription<f110_msgs::msg::ObstacleArray>(
      input_topic_, 10,
      std::bind(&TrackingNode::obstaclesCallback, this, std::placeholders::_1));

    cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      output_topic_, 10);

    RCLCPP_INFO(this->get_logger(), 
      "TrackingNode: %s -> %s", input_topic_.c_str(), output_topic_.c_str());
  }

private:
  void obstaclesCallback(const f110_msgs::msg::ObstacleArray::SharedPtr msg)
  {
    const auto & obstacles = msg->obstacles;

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header = msg->header;
    cloud.header.frame_id = "base_link";  // Unified frame ID

    if (obstacles.empty()) {
      cloud.height = 1;
      cloud.width = 0;
      cloud.is_bigendian = false;
      cloud.is_dense = true;
      cloud_pub_->publish(cloud);
      return;
    }

    // Setup point cloud fields
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(
      3,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(obstacles.size());

    // Fill point cloud
    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");

    for (const auto & obs : obstacles) {
      *iter_x = obs.s_center;  // Forward distance (x in base_link)
      *iter_y = obs.d_center;  // Lateral distance (y in base_link)
      *iter_z = 0.0f;

      ++iter_x;
      ++iter_y;
      ++iter_z;
    }

    cloud_pub_->publish(cloud);
  }

  rclcpp::Subscription<f110_msgs::msg::ObstacleArray>::SharedPtr obs_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;

  std::string input_topic_;
  std::string output_topic_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TrackingNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}