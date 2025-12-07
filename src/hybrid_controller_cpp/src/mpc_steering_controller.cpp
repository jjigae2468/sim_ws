#include "hybrid_controller_cpp/mpc_steering_controller.hpp"
#include <cmath>
#include <limits>
#include <algorithm>

using namespace hybrid_controller_cpp;

MPCSteeringController::MPCSteeringController(rclcpp::Node * node)
: node_(node)
{
    // 파라미터 로드
    horizon_ = node_->declare_parameter("mpc.horizon", 10);
    dt_ = node_->declare_parameter("mpc.dt", 0.1);
    wheel_base_ = node_->declare_parameter("vehicle.wheelbase", 0.33);
    max_steering_angle_ = node_->declare_parameter("vehicle.max_steering_angle", 0.4189); 

    // 가중치 로드
    w_cte_ = node_->declare_parameter("mpc.w_cte", 100.0);
    w_epsi_ = node_->declare_parameter("mpc.w_epsi", 100.0);
    w_delta_ = node_->declare_parameter("mpc.w_delta", 2000.0);
    w_delta_diff_ = node_->declare_parameter("mpc.w_delta_diff", 100.0);
}

// ✅ 변경됨: computeSteering -> computeControl
double MPCSteeringController::computeControl(double x, double y, double yaw, double v,
                        const std::vector<PathPoint>& path, int closest_idx)
{
    if (path.empty() || closest_idx >= (int)path.size()) {
        return 0.0;
    }

    // 간단한 Pure Pursuit Logic (MPC 대체 구현)
    // 실제 곡률(curvature)을 활용한 정교한 제어는 여기서 구현 가능합니다.
    
    int lookahead_idx = closest_idx;
    double lookahead_dist = 0.0;
    double target_dist = v * 0.5; 
    if (target_dist < 0.5) target_dist = 0.5;

    for (size_t i = closest_idx; i < path.size() - 1; ++i) {
        double dx = path[i+1].x - path[i].x;
        double dy = path[i+1].y - path[i].y;
        lookahead_dist += std::sqrt(dx*dx + dy*dy);
        if (lookahead_dist >= target_dist) {
            lookahead_idx = i + 1;
            break;
        }
    }

    double tx = path[lookahead_idx].x;
    double ty = path[lookahead_idx].y;

    double alpha = std::atan2(ty - y, tx - x) - yaw;
    
    // Normalize angle
    while (alpha > M_PI) alpha -= 2.0 * M_PI;
    while (alpha < -M_PI) alpha += 2.0 * M_PI;

    // Pure Pursuit Formula
    double steering_angle = std::atan2(2.0 * wheel_base_ * std::sin(alpha), target_dist);

    if (steering_angle > max_steering_angle_) steering_angle = max_steering_angle_;
    if (steering_angle < -max_steering_angle_) steering_angle = -max_steering_angle_;

    return steering_angle;
}

double MPCSteeringController::solveQP(const Eigen::VectorXd& state, const std::vector<PathPoint>& ref_path)
{
    (void)state;
    (void)ref_path;
    return 0.0;
}
