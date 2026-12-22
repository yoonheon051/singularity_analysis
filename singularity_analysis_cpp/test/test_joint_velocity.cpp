// 관절 속도 추정(JointVelocity) 확인. Python 판의 같은 시험: singularity_analysis/test/test_dashboard.py
#include <gtest/gtest.h>

#include <limits>
#include <optional>

#include <Eigen/Core>

#include "singularity_analysis_cpp/joint_velocity.hpp"

using singularity::JointVelocity;
using Vec = Eigen::VectorXd;

namespace
{
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

Vec pose(double q5)
{
  Vec q = Vec::Zero(6);
  q(4) = q5;
  return q;
}
}  // namespace

TEST(JointVelocity, UsesReportedVelocity)
{
  JointVelocity est;
  Vec v = Vec::Constant(6, 0.2);
  auto got = est.update(pose(1.0), v, 0.0);
  ASSERT_TRUE(got.has_value());
  EXPECT_NEAR((*got - v).norm(), 0.0, 1e-12);
}

TEST(JointVelocity, EstimatesFromDifferenceAndSmooths)
{
  JointVelocity est;
  EXPECT_FALSE(est.update(pose(1.00), std::nullopt, 10.0).has_value());   // 첫 메시지는 모름
  EXPECT_NEAR((*est.update(pose(1.01), std::nullopt, 10.1))(4), 0.1, 1e-9);
  EXPECT_NEAR((*est.update(pose(1.04), std::nullopt, 10.2))(4), 0.3 * 0.3 + 0.7 * 0.1, 1e-9);
}

TEST(JointVelocity, RestartsAfterLongGap)
{
  JointVelocity est;
  est.update(pose(1.00), std::nullopt, 10.0);
  est.update(pose(1.01), std::nullopt, 10.1);
  EXPECT_FALSE(est.update(pose(2.00), std::nullopt, 10.7).has_value());
}

TEST(JointVelocity, NonFiniteReportedFallsBackToEstimate)
{
  // velocity 인터페이스가 없는 관절을 NaN 으로 채워 보내는 경우. 하나만 NaN 이어도 차분으로 추정
  for (double bad : {kNan, kInf, -kInf}) {
    for (bool only_one : {false, true}) {
      Vec v = only_one ? Vec(Vec::Constant(6, 0.5)) : Vec(Vec::Constant(6, bad));
      v(2) = bad;
      JointVelocity est;
      EXPECT_FALSE(est.update(pose(1.00), v, 10.0).has_value());
      auto got = est.update(pose(1.01), v, 10.1);
      ASSERT_TRUE(got.has_value());
      EXPECT_TRUE(got->allFinite());
      EXPECT_NEAR((*got)(4), 0.1, 1e-9);
    }
  }
}
