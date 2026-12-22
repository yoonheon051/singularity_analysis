// 관절 속도 추정 — Python 판 m0609_ros_analyzer.py 의 _joint_velocity 와 같은 규칙 (ROS 와 무관, gtest 로 확인)
#pragma once

#include <optional>

#include <Eigen/Core>

namespace singularity
{

class JointVelocity
{
public:
  static constexpr double kSmoothing = 0.3;   // 차분 추정의 지수 평활 계수
  static constexpr double kMaxGap = 0.5;      // 이보다 오래(초) 끊겼다가 다시 들어오면 처음부터 추정

  /// 관절 속도(rad/s). 아직 모르면 없음
  /// q: 관절각(유한한 값), reported: /joint_states 의 velocity (없으면 nullopt), now: 단조 증가 시각(초)
  /// reported 가 있으면 그대로, 없거나 NaN·무한대가 섞여 있으면 직전 관절각과의 차분을 지수 평활
  std::optional<Eigen::VectorXd> update(
    const Eigen::VectorXd & q, const std::optional<Eigen::VectorXd> & reported, double now)
  {
    if (reported && reported->allFinite()) {
      qdot_ = reported;
      return qdot_;
    }
    if (prev_q_) {
      double dt = now - prev_t_;
      if (dt > kMaxGap) {
        qdot_.reset();
      } else if (dt > 1e-4) {
        Eigen::VectorXd raw = (q - *prev_q_) / dt;
        qdot_ = qdot_ ? Eigen::VectorXd(kSmoothing * raw + (1 - kSmoothing) * *qdot_) : raw;
      }
    }
    prev_q_ = q;
    prev_t_ = now;
    return qdot_;
  }

private:
  std::optional<Eigen::VectorXd> prev_q_, qdot_;
  double prev_t_ = 0.0;
};

}  // namespace singularity
