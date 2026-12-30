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

double stoppable_speed(double distance, double max_acceleration)
{
  if (max_acceleration <= 0) {return std::numeric_limits<double>::infinity();}
  return std::sqrt(2.0 * kBrakeShare * max_acceleration * std::max(0.0, distance));
}

namespace
{
// 지표를 사인으로 보고 잰, 경계까지 남은 각 (rad)
double angle_to_stop(double s, double stop)
{
  return std::asin(std::min(1.0, s)) - std::asin(std::min(1.0, stop));
}
}  // namespace

double braking_bound(double s, double stop, const Vector6d & grad, double max_acceleration)
{
  if (max_acceleration <= 0) {return -std::numeric_limits<double>::infinity();}
  // θ = asin(s) 로 보면 θ̇ = ṡ / cos θ 이고, 줄일 수 있는 θ̈ 은 a |∇s|∞ / cos θ 이다. 그래서 |ṡ| ≤ √(2 a |∇s|∞ cos θ · 남은 각)
  const double cosine = std::sqrt(std::max(0.0, 1.0 - s * s));
  if (cosine < 0.1) {return -std::numeric_limits<double>::infinity();}   // 지표의 꼭대기: 기울기가 0 에 가까워 쓸모없고 경계까지 멂
  return -stoppable_speed(grad.cwiseAbs().maxCoeff() * cosine * angle_to_stop(s, stop), max_acceleration);
}

bool needs_gradients(const Indices & s, const Params & p)
{
  // 지표 하나에 관절이 둘까지 걸리므로(어깨 J2·J3) 다가가는 속도는 최고 관절 속도의 두 배까지로 봄
  const double fastest = p.max_velocity.minCoeff() > 0 ? 2.0 * p.max_velocity.maxCoeff()
    : std::numeric_limits<double>::infinity();
  for (int k = 0; k < kNumKinds; ++k) {
    if (!p.avoid[k]) {continue;}
    if (s[k] < p.stop[k] * p.influence_factor) {return true;}
    if (stoppable_speed(angle_to_stop(s[k], p.stop[k]), p.max_acceleration) < fastest) {return true;}
  }
  return false;
}

namespace
{
constexpr double kMaxMultiplier = 1e6;   // 이만큼 밀어도 못 지키면 지킬 수 없는 제약으로 봄
constexpr int kMaxIterations = 100;      // M0609 에서는 20번 안에 끝남

Vector6d clamp_to_box(const Vector6d & v, const Constraints & c)
{
  return v.cwiseMax(c.lower).cwiseMin(c.upper);
}

// g · clamp(base + m g) ≥ b 를 만족하는 가장 작은 m ≥ 0. 왼쪽은 m 에 대해 줄지 않는 꺾은선이라 꺾이는 점을 차례로 보면 정확히 풀린다
double smallest_multiplier(const Vector6d & base, const Vector6d & g, double b, const Constraints & c)
{
  const auto value = [&](double m) {return g.dot(clamp_to_box(base + m * g, c));};
  double m0 = 0.0, v0 = value(0.0);
  if (v0 >= b) {return 0.0;}

  std::array<double, 13> knots;   // 관절 6개 × (아래, 위) + 끝
  std::size_t n = 0;
  for (int i = 0; i < 6; ++i) {
    if (std::abs(g(i)) < 1e-12) {continue;}
    for (const double edge : {c.lower(i), c.upper(i)}) {
      const double m = (edge - base(i)) / g(i);
      if (m > 0.0 && m < kMaxMultiplier) {knots[n++] = m;}
    }
  }
  knots[n++] = kMaxMultiplier;
  std::sort(knots.begin(), knots.begin() + n);

  for (std::size_t i = 0; i < n; ++i) {
    const double v1 = value(knots[i]);
    if (v1 >= b) {return v1 > v0 ? m0 + (b - v0) * (knots[i] - m0) / (v1 - v0) : m0;}
    m0 = knots[i];
    v0 = v1;
  }
  return kMaxMultiplier;
}

void position_bounds(const Vector6d & q, const Params & p, Vector6d & lower, Vector6d & upper)
{
  for (int i = 0; i < 6; ++i) {
    const double below = std::max(q(i) - (p.lower(i) + p.position_margin), 0.0);
    const double above = std::max((p.upper(i) - p.position_margin) - q(i), 0.0);
    lower(i) = -std::min(p.position_gain * below, stoppable_speed(below, p.max_acceleration));
    upper(i) = std::min(p.position_gain * above, stoppable_speed(above, p.max_acceleration));
  }
}
}  // namespace

Solution solve_constraints(const Vector6d & desired, const Constraints & c)
{
  // 쌍대 문제를 좌표마다 푼다: 답은 q̇ = clamp(desired + Σ mᵢ gᵢ), mᵢ ≥ 0 꼴이고,
  // 한 제약의 mᵢ 를 나머지를 고정한 채 정확히 맞추는 일을 더 바뀌지 않을 때까지 되풀이한다.
  Solution out;
  std::array<double, kNumKinds> m{};
  Vector6d z = desired;   // desired + Σ mᵢ gᵢ
  while (out.iterations < kMaxIterations) {
    ++out.iterations;
    double change = 0.0;
    for (int i = 0; i < c.count; ++i) {
      const Vector6d base = z - m[i] * c.g[i];
      const double next = smallest_multiplier(base, c.g[i], c.b[i], c);
      change = std::max(change, std::abs(next - m[i]) * c.g[i].norm());
      m[i] = next;
      z = base + next * c.g[i];
    }
    if (c.count < 2 || change < 1e-10) {break;}
  }
  out.dq = clamp_to_box(z, c);
  out.box_active = out.dq != z;
  for (int i = 0; i < c.count; ++i) {
    if (m[i] > 0.0) {out.dampers |= kDamperWrist << c.kind[i];}
  }

  // 혹시 덜 수렴했을 때의 안전망: 멈춤(0)이 허용되면 전체를 줄여서라도 다가가는 속도 제한을 지킨다
  if ((c.lower.array() <= 0.0).all() && (c.upper.array() >= 0.0).all()) {
    double scale = 1.0;
    for (int i = 0; i < c.count; ++i) {
      const double rate = c.g[i].dot(out.dq);
      if (c.b[i] <= 0.0 && rate < c.b[i] - 1e-9) {scale = std::min(scale, c.b[i] / rate);}
    }
    out.dq *= scale;
  }
  return out;
}

Solution solve_constraints_in_task(const Vector6d & desired, const Constraints & c, const Matrix6d & J)
{
  Solution out;
  out.dq = desired;

  // 제약을 모두 g · q̇ ≥ b 꼴로: 지표, 그리고 관절마다 아래·위
  constexpr int kMaxRows = kNumKinds + 12;
  std::array<Vector6d, kMaxRows> g;
  std::array<double, kMaxRows> b{};
  int n = 0;
  for (; n < c.count; ++n) {
    g[n] = c.g[n];
    b[n] = c.b[n];
  }
  for (int i = 0; i < 6; ++i) {
    g[n] = Vector6d::Unit(i);
    b[n++] = c.lower(i);
    g[n] = -Vector6d::Unit(i);
    b[n++] = -c.upper(i);
  }
  bool ok = true;
  for (int i = 0; i < n; ++i) {ok = ok && g[i].dot(desired) >= b[i];}
  if (ok) {return out;}

  // M = Jᵀ J + kJointCost² I 기준으로 가장 가까운 점. 답은 desired + Σ mᵢ M⁻¹ gᵢ, mᵢ ≥ 0 꼴이라 mᵢ 를 하나씩 되풀이해 맞춘다
  const Matrix6d M = J.transpose() * J + kJointCost * kJointCost * Matrix6d::Identity();
  const Eigen::LDLT<Matrix6d> ldlt(M);
  std::array<Vector6d, kMaxRows> Mg;   // M⁻¹ gᵢ
  std::array<double, kMaxRows> gain{}, m{};
  for (int i = 0; i < n; ++i) {
    Mg[i] = ldlt.solve(g[i]);
    gain[i] = g[i].dot(Mg[i]);
  }
  while (out.iterations < kMaxIterations) {
    ++out.iterations;
    double change = 0.0;
    for (int i = 0; i < n; ++i) {
      const double next = std::max(0.0, m[i] + (b[i] - g[i].dot(out.dq)) / gain[i]);
      out.dq += (next - m[i]) * Mg[i];
      change = std::max(change, std::abs(next - m[i]) * std::sqrt(gain[i]));
      m[i] = next;
    }
    if (change < 1e-10) {break;}
  }
  for (int i = 0; i < n; ++i) {
    if (m[i] <= 0.0) {continue;}
    if (i < c.count) {
      out.dampers |= kDamperWrist << c.kind[i];
    } else {
      out.box_active = true;
    }
  }
  return out;
}

void add_damper_constraints(Constraints & c, const Indices & s, const Gradients & grads, const Params & p)
{
  for (int k = 0; k < kNumKinds; ++k) {
    if (!p.avoid[k] || grads[k].squaredNorm() < 1e-12) {continue;}   // 기울기가 없으면 어느 쪽으로 가도 지표가 안 바뀜
    const double bound = std::max(
      damper_bound(s[k], p.stop[k], p.stop[k] * p.influence_factor, p.damper_gain, p.escape_gain),
      braking_bound(s[k], p.stop[k], grads[k], p.max_acceleration));
    if (!std::isfinite(bound)) {continue;}
    c.g[c.count] = grads[k];
    c.b[c.count] = bound;
    c.kind[c.count] = k;
    ++c.count;
  }
}

std::uint32_t apply_dampers(Vector6d & dq, const Indices & s, const Gradients & grads, const Params & p)
{
  Constraints c;
  add_damper_constraints(c, s, grads, p);
  const Solution r = solve_constraints(dq, c);
  dq = r.dq;
  return r.dampers;
}

bool apply_position_limits(Vector6d & dq, const Vector6d & q, const Params & p)
{
  Vector6d lower, upper;
  position_bounds(q, p, lower, upper);
  bool changed = false;
  for (int i = 0; i < 6; ++i) {
    const double v = std::clamp(dq(i), lower(i), upper(i));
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
  const double change = (dq - dq_prev).cwiseAbs().maxCoeff();
  if (change <= step) {return false;}
  dq = dq_prev + (dq - dq_prev) * (step / change);
  return true;
}

Result step(const Matrix6d & J, const Vector6d & xdot, const Vector6d & q, const Indices & s,
  const Gradients * grads, const Vector6d & dq_prev, double dt, const Params & p)
{
  Result r;
  r.dq = damped_least_squares(J, xdot, p.dls_epsilon, p.dls_lambda_max, &r.sigma_min, &r.lambda);
  if (r.lambda > 0) {r.active |= kDlsActive;}

  // 2 + 3. 지표 감속과 관절 위치 한계를 한꺼번에. 말단이 명령에서 가장 덜 벗어나게 고친 뒤, 덜 풀린 만큼을 관절 속도에서 마저 지킨다
  Constraints c;
  position_bounds(q, p, c.lower, c.upper);
  if (grads) {add_damper_constraints(c, s, *grads, p);}
  const Solution task = solve_constraints_in_task(r.dq, c, J);
  const Solution first = solve_constraints(task.dq, c);
  r.dq = first.dq;
  r.active |= task.dampers | first.dampers;
  if (task.box_active || first.box_active) {r.active |= kPositionLimit;}

  // 4. 방향을 유지한 채 전체를 줄임 (다가가는 속도도 같이 줄어 2·3 은 그대로 지켜짐)
  r.velocity_scale = scale_to_velocity_limits(r.dq, p.max_velocity);
  if (r.velocity_scale < 1.0) {r.active |= kVelocityScaled;}

  // 5. 줄이기만 하면 2~4 가 깨질 수 있어, 가속도 한계까지 넣은 범위에서 다시 품
  Vector6d limited = r.dq;
  if (apply_acceleration_limit(limited, dq_prev, p.max_acceleration, dt)) {
    r.active |= kAccelLimited;
    const double change = p.max_acceleration * dt;
    for (int i = 0; i < 6; ++i) {
      if (p.max_velocity(i) > 0) {
        c.lower(i) = std::max(c.lower(i), -p.max_velocity(i));
        c.upper(i) = std::min(c.upper(i), p.max_velocity(i));
      }
      // 겹치는 범위가 없으면 가속도 한계 안에서 가장 가까운 값
      c.lower(i) = std::clamp(c.lower(i), dq_prev(i) - change, dq_prev(i) + change);
      c.upper(i) = std::clamp(c.upper(i), dq_prev(i) - change, dq_prev(i) + change);
    }
    const Solution second = solve_constraints(limited, c);
    r.dq = second.dq;
    r.active |= second.dampers;
  }
  if (grads) {
    for (int k = 0; k < kNumKinds; ++k) {r.rate[k] = (*grads)[k].dot(r.dq);}
  }
  return r;
}

}  // namespace singularity_avoidance
