#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <std_msgs/msg/float64.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <vector>
#include <cmath>
#include <limits>

#include "hybrid_controller_cpp/mpc_steering_controller.hpp"
#include "hybrid_controller_cpp/pid_speed_controller.hpp"

using namespace hybrid_controller_cpp;
class HybridController : public rclcpp::Node
{
public:
  HybridController()
  : Node("hybrid_controller"),
    current_x_(0.0),
    current_y_(0.0),
    current_yaw_(0.0),
    current_velocity_(0.0),
    last_steering_angle_(0.0),
    path_received_(false)
  {
    loadParameters();

    steering_controller_ = std::make_unique<MPCSteeringController>(this);
    speed_controller_    = std::make_unique<PIDSpeedController>(this);

    setupROSInterface();

    auto period_ms = static_cast<int>(1000.0 / control_frequency_);
    if (period_ms <= 0) {
      period_ms = 20;  // fallback 50Hz
    }

    control_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(period_ms),
      std::bind(&HybridController::controlLoop, this));

    RCLCPP_INFO(get_logger(),
      "HybridController initialized. control_freq=%.1f Hz, v_max=%.2f m/s",
      control_frequency_, max_velocity_);
  }

private:
  // ROS ì¸í„°íŽ˜ì´ìŠ¤
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr state_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr control_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr viz_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  // ì œì–´ê¸°
  std::unique_ptr<MPCSteeringController> steering_controller_;
  std::unique_ptr<PIDSpeedController>    speed_controller_;

  // ìƒíƒœ
  double current_x_, current_y_, current_yaw_;
  double current_velocity_;
  double last_steering_angle_;

  std::vector<PathPoint> reference_path_;
  bool path_received_;

  // íŒŒë¼ë¯¸í„°
  double control_frequency_;
  double max_velocity_;
  double friction_coefficient_;
  double gravity_;

  bool   enable_speed_based_steering_limit_;
  bool   enable_curvature_based_speed_;

  double steering_limit_base_;
  double steering_limit_speed_factor_;

  double curvature_speed_margin_;
  double min_curvature_threshold_;

  void loadParameters()
  {
    this->declare_parameter("control_frequency", 50.0);
    this->declare_parameter("max_velocity", 8.0);
    this->declare_parameter("friction_coefficient", 0.8);
    this->declare_parameter("gravity", 9.81);

    this->declare_parameter("enable_speed_based_steering_limit", true);
    this->declare_parameter("enable_curvature_based_speed", true);

    this->declare_parameter("steering_limit_base", 0.4);
    this->declare_parameter("steering_limit_speed_factor", 0.5);

    this->declare_parameter("curvature_speed_margin", 0.8);
    this->declare_parameter("min_curvature_threshold", 1e-4);

    this->get_parameter("control_frequency", control_frequency_);
    this->get_parameter("max_velocity", max_velocity_);
    this->get_parameter("friction_coefficient", friction_coefficient_);
    this->get_parameter("gravity", gravity_);

    this->get_parameter("enable_speed_based_steering_limit",
                        enable_speed_based_steering_limit_);
    this->get_parameter("enable_curvature_based_speed",
                        enable_curvature_based_speed_);

    this->get_parameter("steering_limit_base", steering_limit_base_);
    this->get_parameter("steering_limit_speed_factor",
                        steering_limit_speed_factor_);

    this->get_parameter("curvature_speed_margin", curvature_speed_margin_);
    this->get_parameter("min_curvature_threshold", min_curvature_threshold_);
  }

  void setupROSInterface()
  {
    // ì‹œë®¬ í™˜ê²½ì—ì„œëŠ” ë³´í†µ /ego_racecar/odom ì„ /car_state/stateë¡œ remapí•´ì„œ ì‚¬ìš©
    state_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/car_state/state", 10,
      std::bind(&HybridController::stateCallback, this, std::placeholders::_1));

    // /local_plan ë˜ëŠ” /plan ì„ remapí•´ì„œ ì‚¬ìš©
    path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
      "/local_plan", 10,
      std::bind(&HybridController::pathCallback, this, std::placeholders::_1));

    control_pub_ =
      this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("/drive", 10);

    debug_pub_ =
      this->create_publisher<std_msgs::msg::Float64>("/control_debug", 10);

    viz_pub_ =
      this->create_publisher<visualization_msgs::msg::Marker>("/control_visualization", 10);

    RCLCPP_INFO(get_logger(),
      "Subscribing: /car_state/state, /local_plan; Publishing: /drive");
  }

  void stateCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    current_x_ = msg->pose.pose.position.x;
    current_y_ = msg->pose.pose.position.y;

    double qx = msg->pose.pose.orientation.x;
    double qy = msg->pose.pose.orientation.y;
    double qz = msg->pose.pose.orientation.z;
    double qw = msg->pose.pose.orientation.w;

    current_yaw_ = std::atan2(2.0 * (qw * qz + qx * qy),
                              1.0 - 2.0 * (qy * qy + qz * qz));

    current_velocity_ = std::sqrt(
      std::pow(msg->twist.twist.linear.x, 2) +
      std::pow(msg->twist.twist.linear.y, 2));
  }

  void pathCallback(const nav_msgs::msg::Path::SharedPtr msg)
  {
    reference_path_.clear();

    if (msg->poses.empty()) {
      RCLCPP_WARN(get_logger(), "HybridController: received empty path");
      path_received_ = false;
      return;
    }

    const auto & poses = msg->poses;
    reference_path_.reserve(poses.size());

    for (size_t i = 0; i < poses.size(); ++i) {
      PathPoint pt;
      pt.x = poses[i].pose.position.x;
      pt.y = poses[i].pose.position.y;

      if (i < poses.size() - 1) {
        double dx = poses[i+1].pose.position.x - pt.x;
        double dy = poses[i+1].pose.position.y - pt.y;
        pt.yaw = std::atan2(dy, dx);
      } else if (i > 0) {
        pt.yaw = reference_path_.back().yaw;
      } else {
        pt.yaw = 0.0;
      }

      pt.curvature = calculateCurvature(poses, i);
      reference_path_.push_back(pt);
    }

    path_received_ = true;
    RCLCPP_INFO(get_logger(), "HybridController: received path (%zu points)",
                reference_path_.size());
  }

  double calculateCurvature(const std::vector<geometry_msgs::msg::PoseStamped> & poses,
                            size_t idx)
  {
    if (idx == 0 || idx + 1 >= poses.size()) {
      return 0.0;
    }

    double x1 = poses[idx-1].pose.position.x;
    double y1 = poses[idx-1].pose.position.y;
    double x2 = poses[idx].pose.position.x;
    double y2 = poses[idx].pose.position.y;
    double x3 = poses[idx+1].pose.position.x;
    double y3 = poses[idx+1].pose.position.y;

    double a = std::hypot(x2 - x1, y2 - y1);
    double b = std::hypot(x3 - x2, y3 - y2);
    double c = std::hypot(x3 - x1, y3 - y1);

    double s = 0.5 * (a + b + c);
    double area_sq = s * (s - a) * (s - b) * (s - c);
    if (area_sq <= 1e-9) {
      return 0.0;
    }

    double area = std::sqrt(area_sq);
    double curvature = 4.0 * area / (a * b * c);

    double cross = (x2 - x1)*(y3 - y1) - (y2 - y1)*(x3 - x1);
    if (cross < 0.0) {
      curvature = -curvature;
    }
    return curvature;
  }

  void controlLoop()
  {
    if (!path_received_ || reference_path_.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *this->get_clock(), 1000,
                           "HybridController: no reference path");
      publishZeroControl();
      return;
    }

    int closest_idx = findClosestPathPoint();
    double reference_speed = calculateReferenceSpeed(closest_idx);

    double steering_angle = steering_controller_->computeControl(
      current_x_, current_y_, current_yaw_, current_velocity_,
      reference_path_, closest_idx
    );

    if (enable_speed_based_steering_limit_) {
      steering_angle = applySpeedBasedSteeringLimit(steering_angle, current_velocity_);
    }

    double acceleration = speed_controller_->computeControl(
      current_velocity_, reference_speed
    );

    publishControl(steering_angle, reference_speed, acceleration);
    last_steering_angle_ = steering_angle;
  }

  int findClosestPathPoint()
  {
    double min_distance = std::numeric_limits<double>::max();
    int closest_idx = 0;

    for (size_t i = 0; i < reference_path_.size(); ++i) {
      double dx = reference_path_[i].x - current_x_;
      double dy = reference_path_[i].y - current_y_;
      double dist = std::sqrt(dx*dx + dy*dy);
      if (dist < min_distance) {
        min_distance = dist;
        closest_idx = static_cast<int>(i);
      }
    }
    return closest_idx;
  }

  double calculateReferenceSpeed(int path_idx)
  {
    if (!enable_curvature_based_speed_ ||
        path_idx < 0 ||
        path_idx >= static_cast<int>(reference_path_.size())) {
      return max_velocity_;
    }

    double curvature = std::abs(reference_path_[path_idx].curvature);
    if (curvature < min_curvature_threshold_) {
      return max_velocity_;
    }

    double curvature_speed =
      std::sqrt(friction_coefficient_ * gravity_ / curvature);

    curvature_speed *= curvature_speed_margin_;
    return std::min(max_velocity_, curvature_speed);
  }

  double applySpeedBasedSteeringLimit(double steering_angle, double velocity)
  {
    double speed_ratio = std::min(1.0, velocity / max_velocity_);
    double max_steering_at_speed =
      steering_limit_base_ * (1.0 - steering_limit_speed_factor_ * speed_ratio);

    double limited = std::max(-max_steering_at_speed,
                              std::min(max_steering_at_speed, steering_angle));
    return limited;
  }

  void publishControl(double steering_angle,
                      double target_speed,
                      double acceleration)
  {
    ackermann_msgs::msg::AckermannDriveStamped msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "base_link";

    msg.drive.steering_angle = steering_angle;
    msg.drive.speed = target_speed;
    msg.drive.acceleration = acceleration;

    double steering_rate = (steering_angle - last_steering_angle_) * control_frequency_;
    msg.drive.steering_angle_velocity = steering_rate;

    control_pub_->publish(msg);
  }

  void publishZeroControl()
  {
    ackermann_msgs::msg::AckermannDriveStamped msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "base_link";
    msg.drive.steering_angle = 0.0;
    msg.drive.speed = 0.0;
    msg.drive.acceleration = -2.0;
    control_pub_->publish(msg);
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<HybridController>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
