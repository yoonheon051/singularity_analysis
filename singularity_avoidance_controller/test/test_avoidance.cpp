// 회피 계산 시험 — 로봇 없이 M0609 URDF 만으로
//   1. 지표·Jacobian 이 분석 패키지 C++ 판(singularity_analysis_cpp)과 같은지
//   2. DLS · 지표 감속 · 관절 한계가 각각 약속대로 동작하는지
//   3. 손목 특이점을 지나가는 직선 경로(velocity_demo.py 상황)를 닫힌 루프로: 역행렬은 폭주, 이 컨트롤러는 경계를 넘지 않음
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>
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

  sa::Vector6d a = vec6(1.0, -1.0, 0.001, 0, 0, 0);
  EXPECT_TRUE(sa::apply_acceleration_limit(a, sa::Vector6d::Zero(), 5.0, 0.002));
  EXPECT_DOUBLE_EQ(a(0), 0.01);
  EXPECT_DOUBLE_EQ(a(1), -0.01);
  EXPECT_DOUBLE_EQ(a(2), 0.001);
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
  std::printf("DLS + 감속:    최대 관절 속도 %10.2f rad/s, 최대 경로 오차 %7.2f mm, 최소 손목 지표 %.4f, 끝 q5 %+.3f\n",
    f.max_joint_speed, f.max_position_error, f.min_index[0], f.final_q5);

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
}
