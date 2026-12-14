#include "singularity_avoidance_controller/avoidance.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace singularity_avoidance
{

Indices singularity_indices(const Matrix6d & J_end, const Eigen::Matrix3d & J_wrist_linear)
{
  // 손목: det[z4 z5 z6] (말단 Jacobian 의 각속도 행, 4~6열)
  const double wrist = std::abs(J_end.block<3, 3>(3, 3).determinant());
  // 팔꿈치·어깨: 손목 중심을 움직이는 선속도 c1, c2, c3
  const Eigen::Vector3d c1 = J_wrist_linear.col(0), c2 = J_wrist_linear.col(1), c3 = J_wrist_linear.col(2);
  const Eigen::Vector3d cross = c2.cross(c3);
  const double norm_23 = c2.norm() * c3.norm();
  const double elbow = norm_23 > 1e-12 ? cross.norm() / norm_23 : 0.0;
  const double shoulder = cross.norm() > 1e-12
    ? std::abs(c1.dot(cross / cross.norm())) / kArmLength
    : c1.norm() / kArmLength;   // 팔꿈치가 완전히 특이하면 n 이 정해지지 않음 (분석 패키지와 같은 처리)
  return {wrist, elbow, shoulder};
}

Vector6d damped_least_squares(const Matrix6d & J, const Vector6d & xdot, double epsilon, double lambda_max,
  double * sigma_min, double * lambda)
{
  const Eigen::JacobiSVD<Matrix6d> svd(J, Eigen::ComputeFullU | Eigen::ComputeFullV);
  const Vector6d sigma = svd.singularValues();   // 큰 순서
  const double smin = sigma(5);
  const double lam2 = (smin >= epsilon || epsilon <= 0) ? 0.0
    : (1.0 - (smin / epsilon) * (smin / epsilon)) * lambda_max * lambda_max;

  // q̇ = V diag(σ / (σ² + λ²)) Uᵀ ẋ  (= Jᵀ (J Jᵀ + λ² I)⁻¹ ẋ)
  Vector6d coeff = svd.matrixU().transpose() * xdot;
  for (int i = 0; i < 6; ++i) {
    const double den = sigma(i) * sigma(i) + lam2;
    coeff(i) = den > 1e-24 ? coeff(i) * sigma(i) / den : 0.0;   // 정확히 특이하고 감쇠도 없으면 그 방향은 버림
  }
  if (sigma_min) {*sigma_min = smin;}
  if (lambda) {*lambda = std::sqrt(lam2);}
  return svd.matrixV() * coeff;
}

double damper_bound(double s, double stop, double influence, double gain, double escape_gain)
{
  if (s >= influence) {return -std::numeric_limits<double>::infinity();}
  if (s > stop) {return -gain * (s - stop) * (influence - stop) / (influence - s);}
  return escape_gain * (stop - s);
}

bool needs_gradients(const Indices & s, const Params & p)
{
  for (int k = 0; k < kNumKinds; ++k) {
    if (p.avoid[k] && s[k] < p.stop[k] * p.influence_factor) {return true;}
  }
  return false;
}

std::uint32_t apply_dampers(Vector6d & dq, const Indices & s, const Gradients & grads, const Params & p)
{
  std::uint32_t touched = 0;
  // 지표끼리 걸리는 관절이 거의 겹치지 않아(손목 4~6, 팔꿈치 2·3, 어깨 1) 차례로 두 번 고치면 충분
  for (int pass = 0; pass < 2; ++pass) {
    for (int k = 0; k < kNumKinds; ++k) {
      if (!p.avoid[k]) {continue;}
      const double influence = p.stop[k] * p.influence_factor;
      if (s[k] >= influence) {continue;}
      const Vector6d & g = grads[k];
      const double gg = g.squaredNorm();
      if (gg < 1e-12) {continue;}   // 기울기가 없으면 어느 쪽으로 가도 지표가 안 바뀜
      const double bound = damper_bound(s[k], p.stop[k], influence, p.damper_gain, p.escape_gain);
      const double rate = g.dot(dq);
      if (rate < bound) {
        dq += (bound - rate) / gg * g;   // ∇s 방향으로만 고침 = 가장 작은 수정
        touched |= kDamperWrist << k;
      }
    }
  }
  return touched;
}

bool apply_position_limits(Vector6d & dq, const Vector6d & q, const Params & p)
{
  bool changed = false;
  for (int i = 0; i < 6; ++i) {
    const double room_low = q(i) - (p.lower(i) + p.position_margin);
    const double room_up = (p.upper(i) - p.position_margin) - q(i);
    const double lo = -p.position_gain * std::max(room_low, 0.0);
    const double hi = p.position_gain * std::max(room_up, 0.0);
    const double v = std::clamp(dq(i), lo, hi);
    if (v != dq(i)) {
      dq(i) = v;
      changed = true;
    }
  }
  return changed;
}

double scale_to_velocity_limits(Vector6d & dq, const Vector6d & max_velocity)
{
  double ratio = 0;
  for (int i = 0; i < 6; ++i) {
    if (max_velocity(i) > 0) {ratio = std::max(ratio, std::abs(dq(i)) / max_velocity(i));}
  }
  if (ratio <= 1.0) {return 1.0;}
  dq /= ratio;
  return 1.0 / ratio;
}

bool apply_acceleration_limit(Vector6d & dq, const Vector6d & dq_prev, double max_acceleration, double dt)
{
  if (max_acceleration <= 0 || dt <= 0) {return false;}
  const double step = max_acceleration * dt;
  bool changed = false;
  for (int i = 0; i < 6; ++i) {
    const double v = std::clamp(dq(i), dq_prev(i) - step, dq_prev(i) + step);
    if (v != dq(i)) {
      dq(i) = v;
      changed = true;
    }
  }
  return changed;
}

Result step(const Matrix6d & J, const Vector6d & xdot, const Vector6d & q, const Indices & s,
  const Gradients * grads, const Vector6d & dq_prev, double dt, const Params & p)
{
  Result r;
  r.dq = damped_least_squares(J, xdot, p.dls_epsilon, p.dls_lambda_max, &r.sigma_min, &r.lambda);
  if (r.lambda > 0) {r.active |= kDlsActive;}
  if (grads) {r.active |= apply_dampers(r.dq, s, *grads, p);}
  if (apply_position_limits(r.dq, q, p)) {r.active |= kPositionLimit;}
  r.velocity_scale = scale_to_velocity_limits(r.dq, p.max_velocity);
  if (r.velocity_scale < 1.0) {r.active |= kVelocityScaled;}
  if (apply_acceleration_limit(r.dq, dq_prev, p.max_acceleration, dt)) {r.active |= kAccelLimited;}
  if (grads) {
    for (int k = 0; k < kNumKinds; ++k) {r.rate[k] = (*grads)[k].dot(r.dq);}
  }
  return r;
}

}  // namespace singularity_avoidance
