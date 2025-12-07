#ifndef HYBRID_CONTROLLER_CPP__MPC_STEERING_CONTROLLER_HPP_
#define HYBRID_CONTROLLER_CPP__MPC_STEERING_CONTROLLER_HPP_

#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Dense>

namespace hybrid_controller_cpp
{

struct PathPoint {
    double x;
    double y;
    double yaw;
    double v;
    double curvature; // ✅ 추가됨: 곡률 정보
};

class MPCSteeringController
{
public:
  explicit MPCSteeringController(rclcpp::Node * node);

  // ✅ 변경됨: computeSteering -> computeControl (노드 코드와 통일)
  double computeControl(double x, double y, double yaw, double v,
                        const std::vector<PathPoint>& path, int closest_idx);

private:
  rclcpp::Node * node_;
  
  // MPC Parameters
  int horizon_;
  double dt_;
  double wheel_base_;
  double max_steering_angle_;
  
  // Weights
  double w_cte_;
  double w_epsi_;
  double w_v_;
  double w_delta_;
  double w_accel_;
  double w_delta_diff_;
  double w_accel_diff_;

  double solveQP(const Eigen::VectorXd& state, const std::vector<PathPoint>& ref_path);
};

} // namespace hybrid_controller_cpp

#endif // HYBRID_CONTROLLER_CPP__MPC_STEERING_CONTROLLER_HPP_
