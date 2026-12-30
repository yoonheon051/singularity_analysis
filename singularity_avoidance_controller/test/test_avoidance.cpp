// 회피 계산 시험 — 로봇 없이 M0609 URDF 만으로
//   1. 지표·Jacobian 이 분석 패키지 C++ 판(singularity_analysis_cpp)과 같은지
//   2. DLS · 지표 감속 · 관절 한계가 각각 약속대로 동작하는지
//   3. 손목 특이점을 지나가는 직선 경로(velocity_demo.py 상황)를 닫힌 루프로: 역행렬은 폭주, 이 컨트롤러는 경계를 넘지 않음
//   4. 팔꿈치·어깨 특이점, 그리고 둘이 겹치는 자세로 가는 명령을 닫힌 루프로: 어느 경계도 넘지 않고,
//      손이 명령보다 크게 움직이지도 않음 (경계 앞에서 옆으로 휘둘리지 않음)
//   5. 속도 한계를 100% 로 올린 빠른 명령: 가속도 한계 안에서 제때 멈춰 경계도 관절 위치 한계도 넘지 않음
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>
#include <sstream>
#include <string>

#include "singularity_analysis_cpp/kinematics.hpp"
#include "singularity_analysis_cpp/singularity.hpp"
#include "singularity_avoidance_controller/arm_kinematics.hpp"
#include "singularity_avoidance_controller/avoidance.hpp"
#include "singularity_avoidance_controller/line_sim.hpp"

namespace sa = singularity_avoidance;

namespace
{
std::string urdf()
{
  std::ifstream f(SA_M0609_URDF);
  EXPECT_TRUE(f.good()) << SA_M0609_URDF;
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

sa::Vector6d vec6(double a, double b, double c, double d, double e, double f)
{
  sa::Vector6d v;
  v << a, b, c, d, e, f;
  return v;
}

// 보통 자세, 손목·팔꿈치·어깨 특이점 근처 (docs/theory.md 표의 자세)
const sa::Vector6d kPoses[] = {
  vec6(0, -0.3, 1.2, 0, 1.0, 0),
  vec6(0, -0.3, 1.2, 0, 0.05, 0),
  vec6(0, -0.3, 0.05, 0, 1.0, 0),
  vec6(0, -0.65, 1.5, 0, 1.0, 0),
  vec6(0.4, -0.2, 0.9, 0.7, -0.6, 1.1),
};

// config/m0609_controllers.yaml 의 기본값 (URDF 최고 속도 × 0.25, 가속도 5 rad/s²)
sa::Params default_controller_params()
{
  sa::Params p;
  p.max_velocity = 0.25 * sa::m0609_velocity_limits();
  p.max_acceleration = 5.0;
  return p;
}

void expect_never_crosses(const sa::TwistSimResult & r, const sa::Params & p, const std::string & what)
{
  for (int k = 0; k < sa::kNumKinds; ++k) {
    EXPECT_GE(r.min_index[k], p.stop[k] * 0.98) << what << ": " << sa::kKindNames[k];
  }
  EXPECT_LE(r.max_joint_acceleration, p.max_acceleration + 1e-6) << what;
  EXPECT_LE(r.max_joint_speed, p.max_velocity.maxCoeff() + 1e-9) << what;
  EXPECT_LE(r.max_twist_ratio, 1.01) << what << ": 손이 명령보다 크게 움직임";
}
}  // namespace

TEST(Kinematics, SameAsAnalysisPackage)
{
  const std::string xml = urdf();
  sa::ArmKinematics kin(xml);
  singularity::Kinematics ref(xml);
  ASSERT_EQ(kin.joint_names(), ref.joint_names());

  for (const auto & q : kPoses) {
    sa::Matrix6d J;
    Eigen::Matrix3d Jw;
    kin.jacobians(q, J, Jw);
    const Eigen::VectorXd qx = q;
    const Eigen::MatrixXd J_ref = ref.jacobian(qx, "link_6").leftCols(6);
    const Eigen::MatrixXd Jw_ref = ref.jacobian(qx, "link_5");
    EXPECT_LT((J - J_ref).cwiseAbs().maxCoeff(), 1e-12);

    const sa::Indices s = sa::singularity_indices(J, Jw);
    const auto s_ref = singularity::singularity_indices(J_ref, Jw_ref);
    for (int k = 0; k < sa::kNumKinds; ++k) {
      EXPECT_NEAR(s[k], s_ref[k], 1e-12) << sa::kKindNames[k];
      EXPECT_DOUBLE_EQ(sa::kDefaultStop[k], singularity::kLimits[k]);   // 경계값도 분석 패키지와 같게
    }
    EXPECT_DOUBLE_EQ(sa::kArmLength, singularity::kArmLength);

    // 기울기도 분석 패키지(index_gradient)와 같은 전진 차분
    sa::Gradients g;
    kin.gradients(q, s, g);
    const auto g_ref = singularity::index_gradient(ref, qx);
    for (int k = 0; k < sa::kNumKinds; ++k) {
      EXPECT_LT((g[k] - g_ref[k]).cwiseAbs().maxCoeff(), 1e-6) << sa::kKindNames[k];
    }
  }
}

TEST(Kinematics, WristIndexDropsNearQ5Zero)
{
  sa::ArmKinematics kin(urdf());
  const auto normal = kin.indices(kPoses[0]);
  const auto wrist = kin.indices(kPoses[1]);
  EXPECT_GT(normal[sa::kWrist], 0.5);
  EXPECT_LT(wrist[sa::kWrist], sa::kDefaultStop[sa::kWrist]);
}

// 지표가 걸리는 관절: 손목 J5, 팔꿈치 J3, 어깨 J2·J3. 팔꿈치와 어깨가 J3 에서 겹친다
TEST(Kinematics, WhichJointsMoveEachIndex)
{
  sa::ArmKinematics kin(urdf());
  const bool expected[sa::kNumKinds][6] = {
    {false, false, false, false, true, false},
    {false, false, true, false, false, false},
    {false, true, true, false, false, false},
  };
  for (const auto & q : kPoses) {
    sa::Gradients g;
    kin.gradients(q, kin.indices(q), g);
    for (int k = 0; k < sa::kNumKinds; ++k) {
      for (int j = 0; j < 6; ++j) {
        if (!expected[k][j]) {EXPECT_NEAR(g[k](j), 0.0, 1e-6) << sa::kKindNames[k] << " J" << j + 1;}
      }
    }
  }
  sa::Gradients g;
  kin.gradients(kPoses[0], kin.indices(kPoses[0]), g);
  EXPECT_GT(std::abs(g[sa::kWrist](4)), 0.1);
  EXPECT_GT(std::abs(g[sa::kElbow](2)), 0.1);
  EXPECT_GT(std::abs(g[sa::kShoulder](1)), 0.1);
  EXPECT_GT(std::abs(g[sa::kShoulder](2)), 0.1);
}

TEST(Dls, MatchesPseudoInverseAwayFromSingularity)
{
  sa::ArmKinematics kin(urdf());
  sa::Matrix6d J;
  Eigen::Matrix3d Jw;
  kin.jacobians(kPoses[0], J, Jw);
  const sa::Vector6d xdot = vec6(0.05, -0.02, 0.03, 0.1, 0.0, -0.1);
  double smin = 0, lam = 1;
  const sa::Vector6d dq = sa::damped_least_squares(J, xdot, 0.05, 0.05, &smin, &lam);
  EXPECT_GT(smin, 0.05);
  EXPECT_EQ(lam, 0.0);
  EXPECT_LT((J * dq - xdot).norm(), 1e-9);
}

TEST(Dls, BoundedAtExactSingularity)
{
  sa::ArmKinematics kin(urdf());
  sa::Matrix6d J;
  Eigen::Matrix3d Jw;
  kin.jacobians(vec6(0, -0.3, 1.2, 0, 0.0, 0), J, Jw);   // q5 = 0: 손목 완전 특이
  const sa::Vector6d xdot = vec6(0, 0, -0.05, 0.2, 0.2, 0.2);
  double smin = 1, lam = 0;
  const sa::Vector6d dq = sa::damped_least_squares(J, xdot, 0.05, 0.05, &smin, &lam);
  EXPECT_LT(smin, 1e-3);
  EXPECT_NEAR(lam, 0.05, 1e-3);
  EXPECT_TRUE(dq.allFinite());
  // σ/(σ²+λ²) ≤ 1/(2λ) 이므로 |q̇| ≤ |ẋ| / (2λ)
  EXPECT_LE(dq.norm(), xdot.norm() / (2 * 0.05) + 1e-9);
}

TEST(Damper, BoundShape)
{
  const double stop = 0.1, infl = 0.3, k = 2.0;
  EXPECT_TRUE(std::isinf(sa::damper_bound(0.35, stop, infl, k, 0.0)));
  EXPECT_LT(sa::damper_bound(0.29, stop, infl, k, 0.0), sa::damper_bound(0.2, stop, infl, k, 0.0));   // 멀수록 더 허용
  EXPECT_NEAR(sa::damper_bound(0.1, stop, infl, k, 0.0), 0.0, 1e-12);   // 경계에서는 다가가는 속도 0
  EXPECT_DOUBLE_EQ(sa::damper_bound(0.05, stop, infl, k, 0.0), 0.0);   // 안쪽: 더 들어가지만 않음
  EXPECT_DOUBLE_EQ(sa::damper_bound(0.05, stop, infl, k, 4.0), 0.2);   // escape_gain 이 있으면 벗어나는 속도
}

TEST(Damper, RemovesOnlyApproachingComponent)
{
  sa::Params p;
  sa::Indices s = {0.12, 1.0, 1.0};   // 손목만 영향 구간 안
  sa::Gradients g;
  g[0] = vec6(0, 0, 0, 0, 1, 0);   // 손목 지표는 q5 로만 바뀐다고 둠
  g[1] = g[2] = sa::Vector6d::Zero();
  sa::Vector6d dq = vec6(0.3, 0, 0, 0, -1.0, 0.2);   // q5 를 빠르게 줄이는 명령
  const auto touched = sa::apply_dampers(dq, s, g, p);
  EXPECT_EQ(touched, static_cast<std::uint32_t>(sa::kDamperWrist));
  const double bound = sa::damper_bound(0.12, 0.10, 0.30, p.damper_gain, 0.0);
  EXPECT_NEAR(g[0].dot(dq), bound, 1e-12);   // 다가가는 속도가 하한까지 줄어듦
  EXPECT_DOUBLE_EQ(dq(0), 0.3);               // 나머지 관절은 그대로
  EXPECT_DOUBLE_EQ(dq(5), 0.2);

  sa::Vector6d away = vec6(0, 0, 0, 0, +0.5, 0);   // 벗어나는 명령은 건드리지 않음
  EXPECT_EQ(sa::apply_dampers(away, s, g, p), 0u);
  EXPECT_DOUBLE_EQ(away(4), 0.5);

  p.avoid[0] = false;   // 끈 종류는 건드리지 않음
  sa::Vector6d off = vec6(0, 0, 0, 0, -1.0, 0);
  EXPECT_EQ(sa::apply_dampers(off, s, g, p), 0u);
}

// 팔꿈치·어깨처럼 관절이 겹치는 제약 둘이 동시에 걸려도 둘 다 지키고, 그중 원래 명령에 가장 가까운 답이어야 함
TEST(Solver, OverlappingConstraintsHoldTogether)
{
  sa::Constraints c;
  c.count = 2;
  c.g[0] = vec6(0, 0, 0.5, 0, 0, 0);
  c.g[1] = vec6(0, 0.9, -0.45, 0, 0, 0);
  c.b[0] = 0.0;
  c.b[1] = 0.0;
  c.kind[0] = sa::kElbow;
  c.kind[1] = sa::kShoulder;
  const sa::Vector6d d = vec6(0.3, -0.4, -0.2, 0.1, 0, 0);
  const auto r = sa::solve_constraints(d, c);

  // 둘 다 걸릴 때의 정확한 답: d + Gᵀ (G Gᵀ)⁻¹ (b − G d)
  Eigen::Matrix<double, 2, 6> G;
  G << c.g[0].transpose(), c.g[1].transpose();
  const Eigen::Vector2d b(c.b[0], c.b[1]);
  const Eigen::Vector2d m = (G * G.transpose()).inverse() * (b - G * d);
  ASSERT_GT(m.minCoeff(), 0.0);   // 정말 둘 다 걸리는 경우인지
  const sa::Vector6d exact = d + G.transpose() * m;
  EXPECT_LT((r.dq - exact).norm(), 1e-8);
  EXPECT_GE(c.g[0].dot(r.dq), c.b[0] - 1e-9);
  EXPECT_GE(c.g[1].dot(r.dq), c.b[1] - 1e-9);
  EXPECT_EQ(r.dampers, static_cast<std::uint32_t>(sa::kDamperElbow | sa::kDamperShoulder));
  EXPECT_FALSE(r.box_active);
}

TEST(Solver, UsesOtherJointWhenOneIsLimited)
{
  sa::Constraints c;
  c.count = 1;
  c.g[0] = vec6(0, 1.0, 1.0, 0, 0, 0);
  c.b[0] = 0.0;
  c.kind[0] = sa::kShoulder;
  c.upper(1) = 0.1;   // J2 는 0.1 까지만
  const auto r = sa::solve_constraints(vec6(0, 0, -0.5, 0, 0, 0), c);
  EXPECT_NEAR(r.dq(1), 0.1, 1e-9);
  EXPECT_NEAR(r.dq(2), -0.1, 1e-9);   // 모자란 만큼 J3 이 맡음
  EXPECT_TRUE(r.box_active);
}

TEST(Solver, BoxWinsWhenConstraintIsImpossible)
{
  sa::Constraints c;
  c.count = 1;
  c.g[0] = vec6(0, 0, 0, 0, 1.0, 0);
  c.b[0] = 0.0;
  c.kind[0] = sa::kWrist;
  c.lower(4) = -0.51;   // 가속도 한계 때문에 이번 주기에 −0.49 보다 느려질 수 없는 상황
  c.upper(4) = -0.49;
  const auto r = sa::solve_constraints(vec6(0.2, 0, 0, 0, -0.5, 0), c);
  EXPECT_NEAR(r.dq(4), -0.49, 1e-9);   // 가능한 만큼만 줄임
  EXPECT_DOUBLE_EQ(r.dq(0), 0.2);
}

// 팔꿈치 경계에서 곧게 뻗는 명령: J3 만 줄이면 J2 가 남아 손이 옆으로 돈다. 말단 기준으로 고치면 J2 도 같이 줄어야 함
TEST(Solver, TaskSpaceStopsPairedJoint)
{
  sa::ArmKinematics kin(urdf());
  const sa::Vector6d q = vec6(0, 0.75, 0.2, 0, 1.0, 0);
  sa::Matrix6d J;
  Eigen::Matrix3d Jw;
  kin.jacobians(q, J, Jw);
  const sa::Indices s = sa::singularity_indices(J, Jw);
  sa::Gradients g;
  kin.gradients(q, s, g);
  sa::Constraints c;
  c.count = 1;
  c.g[0] = g[sa::kElbow];
  c.b[0] = 0.0;   // 더 펴지지 못함
  c.kind[0] = sa::kElbow;

  // 어깨에서 손목 중심 쪽으로 5 cm/s, 손 방향은 그대로
  const double x = 0.411 * std::sin(q(1)) + 0.368 * std::sin(q(1) + q(2));
  const double z = 0.411 * std::cos(q(1)) + 0.368 * std::cos(q(1) + q(2));
  const sa::Vector6d xdot = vec6(x, 0, z, 0, 0, 0) * (0.05 / std::hypot(x, z));
  const sa::Vector6d d = J.colPivHouseholderQr().solve(xdot);
  ASSERT_GT(std::abs(d(1)), 0.1);   // J2 도 크게 도는 명령인지

  const auto joint = sa::solve_constraints(d, c);
  EXPECT_NEAR(joint.dq(1), d(1), 1e-6);            // 관절 기준: J2 가 그대로 남음
  EXPECT_GT((J * joint.dq).norm(), 3 * xdot.norm());   // 그래서 손이 명령보다 훨씬 빨리 옆으로 감

  const auto task = sa::solve_constraints_in_task(d, c, J);
  EXPECT_GE(c.g[0].dot(task.dq), -1e-9);
  EXPECT_LT((J * task.dq).norm(), 0.2 * xdot.norm());   // 곧게 뻗는 것만 막히므로 거의 멈춤
  EXPECT_EQ(task.dampers, static_cast<std::uint32_t>(sa::kDamperElbow));
  EXPECT_FALSE(task.box_active);

  // 제약 하나일 때의 정확한 답: d + M⁻¹ g (b − g·d) / (gᵀ M⁻¹ g),  M = Jᵀ J + kJointCost² I
  const sa::Matrix6d M = J.transpose() * J + sa::kJointCost * sa::kJointCost * sa::Matrix6d::Identity();
  const sa::Vector6d Mg = M.inverse() * c.g[0];
  const sa::Vector6d exact = d - Mg * (c.g[0].dot(d) / c.g[0].dot(Mg));
  EXPECT_LT((task.dq - exact).norm(), 1e-8);

  // 경계를 따라가는 명령은 그대로 둠
  const sa::Vector6d along = J.colPivHouseholderQr().solve(vec6(0, 0.05, 0, 0, 0, 0));
  const auto free = sa::solve_constraints_in_task(along * (c.g[0].dot(along) >= 0 ? 1.0 : -1.0), c, J);
  EXPECT_EQ(free.dampers, 0u);
  EXPECT_NEAR((J * free.dq).norm(), 0.05, 1e-9);
}

TEST(Limits, PositionVelocityAcceleration)
{
  sa::Params p;
  p.lower = sa::Vector6d::Constant(-1.0);
  p.upper = sa::Vector6d::Constant(1.0);
  const sa::Vector6d q = vec6(-0.96, 0, 0.9, 0, 0, 0);   // 1번: 아래 한계+여유(−0.95) 넘음, 3번: 위 한계에 가까움
  sa::Vector6d dq = vec6(-1.0, 0.5, 1.0, 0, 0, 0);
  EXPECT_TRUE(sa::apply_position_limits(dq, q, p));
  EXPECT_DOUBLE_EQ(dq(0), 0.0);                       // 더 내려가지 못함
  EXPECT_NEAR(dq(2), p.position_gain * 0.05, 1e-12);  // 남은 거리에 비례
  EXPECT_DOUBLE_EQ(dq(1), 0.5);

  sa::Vector6d v = vec6(2.0, 1.0, 0, 0, 0, 0);
  const double scale = sa::scale_to_velocity_limits(v, sa::Vector6d::Constant(1.0));
  EXPECT_DOUBLE_EQ(scale, 0.5);
  EXPECT_DOUBLE_EQ(v(0), 1.0);
  EXPECT_DOUBLE_EQ(v(1), 0.5);   // 방향 유지

  sa::Vector6d a = vec6(1.0, -1.0, 0.1, 0, 0, 0);
  EXPECT_TRUE(sa::apply_acceleration_limit(a, sa::Vector6d::Zero(), 5.0, 0.002));
  EXPECT_DOUBLE_EQ(a(0), 0.01);
  EXPECT_DOUBLE_EQ(a(1), -0.01);
  EXPECT_DOUBLE_EQ(a(2), 0.001);   // 다른 관절도 같은 비율로 → 방향 유지
  sa::Vector6d small = vec6(0.505, 0, 0, 0, 0, 0);
  EXPECT_FALSE(sa::apply_acceleration_limit(small, vec6(0.5, 0, 0, 0, 0, 0), 5.0, 0.002));   // 한계 안이면 그대로
  EXPECT_DOUBLE_EQ(small(0), 0.505);
}

// 제동 거리: 가속도 한계(의 80%)로 줄이면 정확히 경계에서 멈추는 속도까지만 허용
TEST(Limits, BrakingDistance)
{
  const double a = 5.0, stop = 0.10;
  EXPECT_DOUBLE_EQ(sa::stoppable_speed(0.4, a), std::sqrt(2 * sa::kBrakeShare * a * 0.4));
  EXPECT_DOUBLE_EQ(sa::stoppable_speed(-0.1, a), 0.0);
  EXPECT_TRUE(std::isinf(sa::stoppable_speed(0.4, 0.0)));   // 가속도 한계가 없으면 제한 없음

  // 손목 지표 |sin q5|: 지표로 잰 하한이 q5 로 잰 제동 속도와 같아야 함 (사인이 굽은 만큼을 놓치지 않음)
  for (const double q5 : {0.15, 0.6, 1.2}) {
    const sa::Vector6d slope = vec6(0, 0, 0, 0, std::cos(q5), 0);
    const double q5_speed = sa::braking_bound(std::sin(q5), stop, slope, a) / std::cos(q5);
    EXPECT_NEAR(q5_speed, -sa::stoppable_speed(q5 - std::asin(stop), a), 1e-9) << q5;
  }
  const sa::Vector6d g = vec6(0, 0, 0, 0, 1, 0);
  EXPECT_NEAR(sa::braking_bound(stop, stop, g, a), 0.0, 1e-9);
  EXPECT_NEAR(sa::braking_bound(0.05, stop, g, a), 0.0, 1e-12);   // 안쪽에서도 더 들어가지만 않음
  EXPECT_TRUE(std::isinf(sa::braking_bound(0.5, stop, g, 0.0)));

  // 영향 구간 밖이라도 빠르면 기울기가 필요
  sa::Params p;
  const sa::Indices s = {0.8, 0.8, 0.8};
  p.max_velocity = sa::m0609_velocity_limits();
  EXPECT_FALSE(sa::needs_gradients(s, p));   // 가속도 한계 없음
  p.max_acceleration = a;
  EXPECT_TRUE(sa::needs_gradients(s, p));
  p.max_velocity *= 0.25;
  EXPECT_FALSE(sa::needs_gradients(s, p));   // 느리면 더 가까이 가서 줄여도 멈출 수 있음

  // 관절 위치 한계도 같은 방식
  p.lower = sa::Vector6d::Constant(-2.0);
  p.upper = sa::Vector6d::Constant(2.0);
  sa::Vector6d dq = sa::Vector6d::Constant(3.0);
  EXPECT_TRUE(sa::apply_position_limits(dq, sa::Vector6d::Constant(1.45), p));
  EXPECT_NEAR(dq(0), sa::stoppable_speed(0.5, a), 1e-9);
}

TEST(LineThroughWristSingularity, InverseExplodesAvoidanceHolds)
{
  sa::ArmKinematics kin(urdf());

  sa::Params dls;
  dls.avoid = {false, false, false};
  dls.max_velocity = sa::Vector6d::Constant(1e9);
  sa::Params full;
  full.max_velocity = sa::m0609_velocity_limits();

  const auto inv = sa::simulate_line(kin, sa::Method::kInverse, dls);
  const auto d = sa::simulate_line(kin, sa::Method::kAvoidance, dls);
  const auto f = sa::simulate_line(kin, sa::Method::kAvoidance, full);
  std::printf("역행렬:        최대 관절 속도 %10.2f rad/s, 최대 경로 오차 %7.2f mm, 최소 손목 지표 %.4f, 끝 q5 %+.3f\n",
    inv.max_joint_speed, inv.max_position_error, inv.min_index[0], inv.final_q5);
  std::printf("DLS:           최대 관절 속도 %10.2f rad/s, 최대 경로 오차 %7.2f mm, 최소 손목 지표 %.4f, 끝 q5 %+.3f\n",
    d.max_joint_speed, d.max_position_error, d.min_index[0], d.final_q5);
  std::printf("DLS + 감속:    최대 관절 속도 %10.2f rad/s, 최대 경로 오차 %7.2f mm, 최소 손목 지표 %.4f, 끝 q5 %+.3f, 최대 자세 오차 %.2f°\n",
    f.max_joint_speed, f.max_position_error, f.min_index[0], f.final_q5, f.max_rotation_error);

  // 역행렬: 특이점에서 폭주 (Python velocity_demo 는 5,558 rad/s)
  EXPECT_GT(inv.max_joint_speed, 100.0);
  EXPECT_LT(inv.min_index[0], 0.01);   // 특이점을 실제로 지나감

  // DLS 만: 속도는 작지만 특이점은 그대로 지나감 (Python: 0.21 rad/s, 0.49 mm)
  EXPECT_LT(d.max_joint_speed, 1.0);
  EXPECT_LT(d.max_position_error, 2.0);
  EXPECT_LT(d.final_q5, 0.0);

  // 이 컨트롤러: 손목 지표가 경계(0.10) 아래로 내려가지 않고, q5 가 0 을 넘어가지 않음 (대신 경로를 포기)
  EXPECT_GE(f.min_index[0], 0.10 * 0.98);
  EXPECT_GT(f.final_q5, 0.0);
  const sa::Vector6d lim = sa::m0609_velocity_limits();
  EXPECT_LE(f.max_joint_speed, lim.maxCoeff() + 1e-9);
  EXPECT_LT(f.max_joint_speed, 1.0);      // 경계에서 J4·J6 이 반대로 헛돌지 않음 (관절 비용이 없으면 2.9 rad/s)
  EXPECT_LT(f.max_rotation_error, 5.0);   // 막힌 만큼 덜 갈 뿐 손이 크게 기울지 않음
}

TEST(TwistTowardSingularity, ElbowStopsAtBoundary)
{
  sa::ArmKinematics kin(urdf());
  const sa::Params p = default_controller_params();
  // 팔을 뻗는 쪽(앞+위)으로 계속 명령
  const auto r = sa::simulate_twist(kin, vec6(0, 0.5, 0.6, 0, 1.0, 0), vec6(0.05, 0, 0.05, 0, 0, 0), p, 4.0);
  std::printf("팔꿈치: 최소 지표 %.4f (경계 %.2f), 끝 q3 %+.3f\n", r.min_index[sa::kElbow], p.stop[sa::kElbow], r.final_q(2));
  expect_never_crosses(r, p, "elbow");
  EXPECT_LT(r.min_index[sa::kElbow], p.stop[sa::kElbow] * 1.1);   // 실제로 경계까지 갔는지
  EXPECT_GT(r.final_q(2), 0.0);                                   // 팔꿈치가 뒤집히지 않음
}

// 손을 어깨에서 멀어지는 쪽으로 곧게 미는 명령. 예전: 경계 앞에서 J2 가 계속 돌아 옆으로 255 mm 휘둘리고 51° 기울었음
TEST(TwistTowardSingularity, StraightStretchDoesNotSwing)
{
  sa::ArmKinematics kin(urdf());
  const sa::Params p = default_controller_params();
  const sa::Vector6d q0 = vec6(0, 0.35, 1.1, 0, 1.0, 0);
  const double x = 0.411 * std::sin(q0(1)) + 0.368 * std::sin(q0(1) + q0(2));
  const double z = 0.411 * std::cos(q0(1)) + 0.368 * std::cos(q0(1) + q0(2));
  const double left = (0.411 + 0.368 - std::hypot(x, z)) * 1000.0;   // 다 뻗기까지 남은 거리 (mm)
  const auto r = sa::simulate_twist(kin, q0, vec6(x, 0, z, 0, 0, 0) * (0.05 / std::hypot(x, z)), p, 4.0);
  std::printf("곧게 뻗기: %.1f mm 중 %.1f mm 감, 옆으로 %.1f mm, 기울어짐 %.2f°, 손 속도/명령 %.2f, 최소 팔꿈치 지표 %.4f\n",
    left, r.along, r.sideways, r.rotation, r.max_twist_ratio, r.min_index[sa::kElbow]);
  expect_never_crosses(r, p, "곧게 뻗기");
  EXPECT_LT(r.min_index[sa::kElbow], p.stop[sa::kElbow] * 1.1);   // 실제로 경계까지 갔는지
  EXPECT_GT(r.along, 0.95 * left);
  EXPECT_LT(r.sideways, 3.0);
  EXPECT_LT(r.rotation, 2.0);
}

// 관절 위치 한계도 같은 문제: J3 가 접히는 한계(150°)에 닿아도 다른 관절이 남아 손이 휘둘리지 않아야 함
TEST(TwistTowardSingularity, JointLimitDoesNotSwing)
{
  sa::ArmKinematics kin(urdf());
  sa::Params p = default_controller_params();
  p.lower = vec6(-6.2832, -6.2832, -2.618, -6.2832, -6.2832, -6.2832);
  p.upper = -p.lower;
  const auto r = sa::simulate_twist(kin, vec6(0, -0.6, 2.3, 0, 1.2, 0), vec6(-0.05, 0, -0.03, 0, 0, 0), p, 4.0);
  std::printf("J3 한계:  끝 q3 %.3f (한계 %.3f), 옆으로 %.1f mm, 기울어짐 %.2f°, 손 속도/명령 %.2f\n",
    r.final_q(2), p.upper(2), r.sideways, r.rotation, r.max_twist_ratio);
  expect_never_crosses(r, p, "J3 한계");
  EXPECT_GT(r.final_q(2), p.upper(2) - p.position_margin - 0.02);   // 실제로 한계까지 갔는지
  EXPECT_LE(r.final_q(2), p.upper(2) - p.position_margin + 1e-3);
  EXPECT_LT(r.rotation, 2.0);
}

TEST(TwistTowardSingularity, ShoulderStopsAtBoundary)
{
  sa::ArmKinematics kin(urdf());
  const sa::Params p = default_controller_params();
  // 손을 1번 축 쪽으로 당기는 명령
  const auto r = sa::simulate_twist(kin, vec6(0, -0.3, 1.2, 0, 1.0, 0), vec6(-0.05, 0, 0, 0, 0, 0), p, 4.0);
  std::printf("어깨:   최소 지표 %.4f (경계 %.2f)\n", r.min_index[sa::kShoulder], p.stop[sa::kShoulder]);
  expect_never_crosses(r, p, "shoulder");
  EXPECT_LT(r.min_index[sa::kShoulder], p.stop[sa::kShoulder] * 1.1);
}

// 제약을 하나씩 차례로 고치던 예전 방식에서 경계를 넘던 경우
TEST(TwistTowardSingularity, ElbowAndShoulderTogether)
{
  sa::ArmKinematics kin(urdf());
  const sa::Params p = default_controller_params();
  // 어깨를 고치면서 J3 을 움직여 팔꿈치 제약이 다시 깨지던 경우 (예전: 팔꿈치 0.069)
  const auto a = sa::simulate_twist(kin, vec6(0, -0.26, 0.21, 0, 0.47, 0), vec6(0.12, 0.01, 0.16, 0, 0, 0), p);
  // 마지막에 가속도로 자르면서 어깨 제약이 깨지던 경우 (예전: 어깨 0.0457)
  const auto b = sa::simulate_twist(kin, vec6(0, 0.15, -0.45, 0, 1.26, 0), vec6(0.19, 0.07, -0.13, 0, 0, 0), p);
  std::printf("겹침 A: 최소 팔꿈치 %.4f 어깨 %.4f\n겹침 B: 최소 팔꿈치 %.4f 어깨 %.4f\n",
    a.min_index[sa::kElbow], a.min_index[sa::kShoulder], b.min_index[sa::kElbow], b.min_index[sa::kShoulder]);
  expect_never_crosses(a, p, "겹침 A");
  expect_never_crosses(b, p, "겹침 B");
}

TEST(TwistTowardSingularity, RandomCommandsNeverCross)
{
  sa::ArmKinematics kin(urdf());
  const sa::Params p = default_controller_params();
  std::mt19937 rng(20261222);   // 순서가 표준으로 정해져 있어 어느 PC 에서나 같은 경우를 시험
  const auto uniform = [&](double lo, double hi) {return lo + (hi - lo) * (rng() / 4294967296.0);};
  int runs = 0;
  while (runs < 200) {
    const double side = rng() % 2 ? 1.0 : -1.0;
    const sa::Vector6d q = vec6(0, uniform(-0.6, 0.6), side * uniform(0.12, 0.6), uniform(-0.5, 0.5),
        uniform(0.2, 1.2), 0);
    const auto s = kin.indices(q);
    bool outside = true;   // 경계 바깥에서 시작하는 경우만
    for (int k = 0; k < sa::kNumKinds; ++k) {outside = outside && s[k] > p.stop[k] * 1.05;}
    if (!outside) {continue;}
    const sa::Vector6d xdot = vec6(uniform(-0.25, 0.25), uniform(-0.25, 0.25), uniform(-0.25, 0.25),
        uniform(-0.5, 0.5), uniform(-0.5, 0.5), uniform(-0.5, 0.5));
    expect_never_crosses(sa::simulate_twist(kin, q, xdot, p), p, "무작위 " + std::to_string(runs));
    ++runs;
  }
}

// 속도 한계 100% + 빠른 명령. 예전: 영향 구간에 들어온 뒤에야 줄이기 시작해, 제때 멈추지 못하고 경계를 넘는 일이 많았음
TEST(TwistTowardSingularity, FastCommandsStopInTime)
{
  sa::ArmKinematics kin(urdf());
  sa::Params p = default_controller_params();
  p.max_velocity = sa::m0609_velocity_limits();
  p.lower = vec6(-6.2832, -6.2832, -2.618, -6.2832, -6.2832, -6.2832);
  p.upper = -p.lower;
  std::mt19937 rng(20261230);
  const auto uniform = [&](double lo, double hi) {return lo + (hi - lo) * (rng() / 4294967296.0);};
  for (const double speed : {0.25, 0.5}) {
    int runs = 0, at_boundary = 0, crossed = 0, at_limit = 0;
    double lowest = 1e9, closest = 1e9;
    while (runs < 60) {
      sa::Vector6d q, xdot;
      for (int i = 0; i < 6; ++i) {q(i) = uniform(-1, 1);}
      q = q.cwiseProduct(vec6(3, 1.6, 2.5, 3, 2.5, 3));
      const auto s = kin.indices(q);
      bool outside = true;
      for (int k = 0; k < sa::kNumKinds; ++k) {outside = outside && s[k] > p.stop[k] * 1.05;}
      if (!outside) {continue;}
      for (int i = 0; i < 6; ++i) {xdot(i) = uniform(-1, 1);}
      xdot.head<3>() *= speed / xdot.head<3>().norm();         // m/s
      xdot.tail<3>() *= 2.0 * speed / xdot.tail<3>().norm();   // rad/s
      const auto r = sa::simulate_twist(kin, q, xdot, p, 3.0);
      double ratio = 1e9;   // 경계에 견준 지표의 최솟값
      for (int k = 0; k < sa::kNumKinds; ++k) {ratio = std::min(ratio, r.min_index[k] / p.stop[k]);}
      EXPECT_LE(r.max_joint_acceleration, p.max_acceleration + 1e-6);
      EXPECT_LE(r.max_joint_speed, p.max_velocity.maxCoeff() + 1e-9);
      lowest = std::min(lowest, ratio);
      closest = std::min(closest, r.min_limit_distance);
      crossed += ratio < 0.98;
      at_boundary += ratio < 1.1;
      at_limit += r.min_limit_distance < p.position_margin + 0.01;
      ++runs;
    }
    std::printf("빠른 명령 %.2f m/s: %d번 중 경계까지 간 것 %d번, 넘은 것 %d번 (최소 지표/경계 %.3f), "
      "관절 한계까지 간 것 %d번 (남은 거리 %.4f rad)\n", speed, runs, at_boundary, crossed, lowest, at_limit, closest);
    EXPECT_GT(at_boundary, 10) << speed;   // 실제로 경계까지 가는 명령들인지
    EXPECT_EQ(crossed, 0) << speed;
    EXPECT_GE(closest, p.position_margin - 1e-3) << speed;
  }
}
