#include "singularity_avoidance_controller/line_sim.hpp"

#include <algorithm>
#include <cmath>

namespace singularity_avoidance
{

Vector6d m0609_velocity_limits()
{
  Vector6d v;
  v << 2.618, 2.618, 3.1416, 3.927, 3.927, 3.927;
  return v;
}

LineSimResult simulate_line(ArmKinematics & kin, Method method, const Params & params,
  double distance, double duration, double dt, double gain)
{
  Vector6d q;
  q << 0.0, -0.3, 1.2, 0.0, 0.3, 0.0;
  const Eigen::Isometry3d T0 = kin.forward(q);
  const Eigen::Vector3d p0 = T0.translation();
  const Eigen::Matrix3d R0 = T0.linear();
  const Eigen::Vector3d v(0.0, 0.0, -distance / duration);

  LineSimResult res;
  Vector6d dq_prev = Vector6d::Zero();
  const int n = static_cast<int>(duration / dt) + 1;
  for (int k = 0; k < n; ++k) {
    const double t = k * dt;
    const Eigen::Isometry3d T = kin.forward(q);
    const Eigen::AngleAxisd rot(R0 * T.linear().transpose());
    Vector6d e;
    e.head<3>() = p0 + v * t - T.translation();
    e.tail<3>() = rot.angle() * rot.axis();
    Vector6d xdot;
    xdot << v, 0.0, 0.0, 0.0;
    xdot += gain * e;

    Matrix6d J;
    Eigen::Matrix3d Jw;
    kin.jacobians(q, J, Jw);
    const Indices s = singularity_indices(J, Jw);

    Vector6d dq;
    if (method == Method::kInverse) {
      dq = J.colPivHouseholderQr().solve(xdot);   // 정확히 특이해도 최소제곱 해를 냄
    } else {
      Gradients g;
      const bool need = needs_gradients(s, params);
      if (need) {kin.gradients(q, s, g);}
      const Result r = step(J, xdot, q, s, need ? &g : nullptr, dq_prev, dt, params);
      dq = r.dq;
      res.max_lambda = std::max(res.max_lambda, r.lambda);
    }

    res.max_joint_speed = std::max(res.max_joint_speed, dq.cwiseAbs().maxCoeff());
    res.max_position_error = std::max(res.max_position_error, e.head<3>().norm() * 1000.0);
    res.final_position_error = e.head<3>().norm() * 1000.0;
    res.max_rotation_error = std::max(res.max_rotation_error, e.tail<3>().norm() * 57.29577951308232);
    for (int i = 0; i < kNumKinds; ++i) {res.min_index[i] = std::min(res.min_index[i], s[i]);}
    q += dq * dt;
    dq_prev = dq;
    ++res.steps;
  }
  res.final_q5 = q(4);
  return res;
}

TwistSimResult simulate_twist(ArmKinematics & kin, const Vector6d & q0, const Vector6d & xdot, const Params & params,
  double duration, double dt)
{
  TwistSimResult res;
  Vector6d q = q0;
  Vector6d dq_prev = Vector6d::Zero();
  const Eigen::Isometry3d T0 = kin.forward(q0);
  const Eigen::Vector3d line = xdot.head<3>().norm() > 1e-9 ? Eigen::Vector3d(xdot.head<3>().normalized())
    : Eigen::Vector3d(Eigen::Vector3d::Zero());
  const int n = static_cast<int>(std::lround(duration / dt));
  for (int i = 0; i <= n; ++i) {
    Matrix6d J;
    Eigen::Matrix3d Jw;
    kin.jacobians(q, J, Jw);
    const Indices s = singularity_indices(J, Jw);
    for (int k = 0; k < kNumKinds; ++k) {res.min_index[k] = std::min(res.min_index[k], s[k]);}
    res.min_limit_distance = std::min({res.min_limit_distance, (params.upper - q).minCoeff(),
          (q - params.lower).minCoeff()});
    const Eigen::Isometry3d T = kin.forward(q);
    const Eigen::Vector3d moved = T.translation() - T0.translation();
    res.along = moved.dot(line) * 1000.0;
    res.sideways = std::max(res.sideways, (moved - moved.dot(line) * line).norm() * 1000.0);
    res.rotation = Eigen::AngleAxisd(T.linear() * T0.linear().transpose()).angle() * 57.29577951308232;
    if (i == n) {break;}   // 마지막은 끝 자세만 확인

    Gradients g;
    const bool need = needs_gradients(s, params);
    if (need) {kin.gradients(q, s, g);}
    const Vector6d dq = step(J, xdot, q, s, need ? &g : nullptr, dq_prev, dt, params).dq;
    res.max_joint_speed = std::max(res.max_joint_speed, dq.cwiseAbs().maxCoeff());
    res.max_joint_acceleration = std::max(res.max_joint_acceleration, (dq - dq_prev).cwiseAbs().maxCoeff() / dt);
    if (xdot.norm() > 0) {res.max_twist_ratio = std::max(res.max_twist_ratio, (J * dq).norm() / xdot.norm());}
    q += dq * dt;
    dq_prev = dq;
  }
  res.final_q = q;
  return res;
}

}  // namespace singularity_avoidance
