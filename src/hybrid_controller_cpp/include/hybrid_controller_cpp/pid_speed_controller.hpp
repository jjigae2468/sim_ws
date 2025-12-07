#ifndef HYBRID_CONTROLLER_CPP__PID_SPEED_CONTROLLER_HPP_
#define HYBRID_CONTROLLER_CPP__PID_SPEED_CONTROLLER_HPP_

#include <rclcpp/rclcpp.hpp>

namespace hybrid_controller_cpp
{

class PIDSpeedController
{
public:
  explicit PIDSpeedController(rclcpp::Node * node);
  
  double computeControl(double current_speed, double target_speed);
  void reset();

private:
  double saturate(double value, double min_val, double max_val);

  rclcpp::Node * node_;
  bool initialized_;
  double previous_time_;
  double previous_error_;
  double integral_error_;

  // PID Gains & Constraints
  double kp_;
  double ki_;
  double kd_;
  double max_integral_;
  double max_acceleration_;
  double max_deceleration_;
};

} // namespace hybrid_controller_cpp

#endif // HYBRID_CONTROLLER_CPP__PID_SPEED_CONTROLLER_HPP_
