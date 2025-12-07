#include "hybrid_controller_cpp/pid_speed_controller.hpp"

// 네임스페이스 사용 선언 (이게 없어서 에러가 났을 확률이 높습니다)
using namespace hybrid_controller_cpp;

PIDSpeedController::PIDSpeedController(rclcpp::Node * node)
: node_(node), initialized_(false), 
  previous_error_(0.0), integral_error_(0.0)
{
  // 파라미터 로드
  kp_ = node_->declare_parameter<double>("pid.kp", 1.0);
  ki_ = node_->declare_parameter<double>("pid.ki", 0.0);
  kd_ = node_->declare_parameter<double>("pid.kd", 0.0);
  
  max_integral_ = node_->declare_parameter<double>("pid.max_integral", 1.0);
  max_acceleration_ = node_->declare_parameter<double>("pid.max_acceleration", 1.0);
  max_deceleration_ = node_->declare_parameter<double>("pid.max_deceleration", 1.0);
}

double PIDSpeedController::computeControl(double current_speed, double target_speed)
{
  const double current_time = node_->get_clock()->now().seconds();

  if (!initialized_) {
    previous_time_ = current_time;
    previous_error_ = target_speed - current_speed;
    initialized_ = true;
    return 0.0;
  }

  const double dt = current_time - previous_time_;
  
  // dt가 너무 작거나 튀는 경우 방지
  if (dt <= 0.0001) {
    return 0.0; // 이전 제어값 유지 혹은 0 반환
  }

  const double error = target_speed - current_speed;

  // P Term
  const double p_term = kp_ * error;

  // I Term
  integral_error_ += error * dt;
  integral_error_ = saturate(integral_error_, -max_integral_, max_integral_);
  const double i_term = ki_ * integral_error_;

  // D Term
  const double error_rate = (error - previous_error_) / dt;
  const double d_term = kd_ * error_rate;

  // Output (Acceleration)
  double acceleration = p_term + i_term + d_term;
  acceleration = saturate(acceleration, -max_deceleration_, max_acceleration_);

  // State Update
  previous_time_ = current_time;
  previous_error_ = error;

  // Debugging (가끔 출력)
  // RCLCPP_DEBUG(node_->get_logger(), "Err: %.2f, Acc: %.2f", error, acceleration);

  return acceleration;
}

void PIDSpeedController::reset()
{
  integral_error_ = 0.0;
  previous_error_ = 0.0;
  initialized_ = false;
  RCLCPP_INFO(node_->get_logger(), "PID controller reset");
}

double PIDSpeedController::saturate(double value, double min_val, double max_val)
{
  if (value > max_val) return max_val;
  if (value < min_val) return min_val;
  return value;
}
