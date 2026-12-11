// C++ 판이 Python 판과 같은 값을 내는지: test/reference.json (make_reference.py 가 Python 판으로 만든 값) 과 비교
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "singularity_analysis_cpp/json.hpp"
#include "singularity_analysis_cpp/kinematics.hpp"
#include "singularity_analysis_cpp/singularity.hpp"

using singularity::Json;
namespace sg = singularity;

namespace
{
std::string read_file(const std::string & path)
{
  std::ifstream f(path);
  EXPECT_TRUE(f.good()) << path;
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

const sg::Kinematics & robot()
{
  static sg::Kinematics kin(read_file(SA_M0609_URDF));
  return kin;
}

const Json & reference()
{
  static Json ref = Json::parse(read_file(SA_REFERENCE_JSON));
  return ref;
}

Eigen::VectorXd vec(const Json & j)
{
  auto v = j.numbers();
  return Eigen::Map<Eigen::VectorXd>(v.data(), static_cast<Eigen::Index>(v.size()));
}

Eigen::MatrixXd mat(const Json & j)
{
  Eigen::MatrixXd m(j.size(), j[0].size());
  for (std::size_t r = 0; r < j.size(); ++r) {
    for (std::size_t c = 0; c < j[r].size(); ++c) {m(r, c) = j[r][c].as_number();}
  }
  return m;
}

Eigen::MatrixXd ellipsoid_matrix(const sg::Ellipsoid & e)
{
  return e.axes * e.radii.cwiseAbs2().asDiagonal() * e.axes.transpose();
}

constexpr double kTol = 1e-6;

/// 두 JSON 이 같은지 (숫자는 kTol 안에서). 다르면 경로를 붙여 실패로 기록
void expect_json_near(const Json & want, const Json & got, const std::string & path)
{
  // 완전히 특이한 자세의 조건수(σmin ≈ 1e-17)는 반올림 오차 덩어리라 값 비교가 의미 없다
  if (path.size() >= 17 && path.compare(path.size() - 17, 17, ".condition_number") == 0 &&
    want.type() == Json::Type::Number && want.as_number() > 1e12)
  {
    EXPECT_TRUE(got.is_null() || got.as_number() > 1e12) << path;
    return;
  }
  ASSERT_EQ(want.type(), got.type()) << path << ": 기대 " << want.dump() << " / C++ " << got.dump();
  switch (want.type()) {
    case Json::Type::Number: {
      EXPECT_EQ(want.is_int(), got.is_int()) << path << ": 정수/실수 모양";
      double w = want.as_number(), g = got.as_number();
      EXPECT_NEAR(w, g, kTol * std::max(1.0, std::abs(w))) << path;
      break;
    }
    case Json::Type::Bool: EXPECT_EQ(want.as_bool(), got.as_bool()) << path; break;
    case Json::Type::String: EXPECT_EQ(want.as_string(), got.as_string()) << path; break;
    case Json::Type::Array:
      ASSERT_EQ(want.size(), got.size()) << path;
      for (std::size_t i = 0; i < want.size(); ++i) {
        expect_json_near(want[i], got[i], path + "[" + std::to_string(i) + "]");
      }
      break;
    case Json::Type::Object:
      ASSERT_EQ(want.size(), got.size()) << path << ": 열쇠 수";
      for (std::size_t i = 0; i < want.members().size(); ++i) {
        const auto & [key, value] = want.members()[i];
        ASSERT_EQ(key, got.members()[i].first) << path << ": 열쇠 순서";
        expect_json_near(value, got[key], path + "." + key);
      }
      break;
    case Json::Type::Null: break;
  }
}
}  // namespace

TEST(Kinematics, ArmChainHasSixJoints)
{
  const auto & kin = robot();
  EXPECT_EQ(kin.root_link(), "base_link");
  EXPECT_EQ(kin.joint_names(), sg::kJointNames);
  EXPECT_TRUE(kin.has_link("link_5"));
  EXPECT_FALSE(kin.has_link("no_such_link"));
}

TEST(Kinematics, GripperAfterEndLinkIsIgnored)
{
  // link_6 뒤에 그리퍼 관절을 붙여도 팔 사슬은 6축 그대로 (Python 판 arm_only_urdf 와 같은 효과)
  std::string urdf = read_file(SA_M0609_URDF);
  const std::string extra =
    R"(<link name="gripper"/><joint name="gripper_joint" type="revolute"><parent link="link_6"/>)"
    R"(<child link="gripper"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint></robot>)";
  urdf.replace(urdf.rfind("</robot>"), 8, extra);
  sg::Kinematics kin(urdf);
  EXPECT_EQ(kin.joint_names(), sg::kJointNames);
  Eigen::VectorXd q(6);
  q << 0.1, -0.3, 1.2, 0.2, 1.0, 0.3;
  EXPECT_TRUE(kin.jacobian(q, "link_6").isApprox(robot().jacobian(q, "link_6"), 1e-12));
}

TEST(Kinematics, MissingEndLinkThrows)
{
  EXPECT_THROW(sg::Kinematics("<robot name='x'><link name='base_link'/></robot>"), std::runtime_error);
  EXPECT_THROW(sg::Kinematics("not xml"), std::runtime_error);
}

TEST(Reference, MatchesPythonForEveryPose)
{
  const Json & cases = reference()["cases"];
  ASSERT_GE(cases.size(), 6u);
  for (const Json & c : cases.items()) {
    const std::string name = c["name"].as_string();
    SCOPED_TRACE(name);
    Eigen::VectorXd q = vec(c["q"]);
    Eigen::VectorXd qdot = vec(c["qdot"]);
    sg::Analysis a = sg::analyze(robot(), q);

    // Jacobian (말단 · 손목 중심)
    EXPECT_TRUE(a.J.isApprox(mat(c["J"]), 1e-9) || (a.J - mat(c["J"])).norm() < 1e-9) << a.J;
    Eigen::MatrixXd J_wrist = robot().jacobian(q, sg::kWristLink);
    EXPECT_LT((J_wrist - mat(c["J_wrist"])).norm(), 1e-9);

    // 지표 · 종류
    EXPECT_NEAR(a.manipulability, c["manipulability"].as_number(), 1e-9);
    EXPECT_NEAR(a.sigma_min, c["sigma_min"].as_number(), 1e-9);
    if (!c["condition_number"].is_null() && c["condition_number"].as_number() < 1e12) {
      EXPECT_NEAR(a.condition_number, c["condition_number"].as_number(), 1e-6 * c["condition_number"].as_number());
    }
    ASSERT_TRUE(a.indices.has_value());
    for (int k = 0; k < sg::kNumKinds; ++k) {
      EXPECT_NEAR((*a.indices)[k], c["indices"][sg::kKindNames[k]].as_number(), 1e-9) << sg::kKindNames[k];
    }
    EXPECT_EQ(sg::label(a.types), c["type"].as_string());

    // 타원체 (축 부호와 상관없는 U diag(σ²) Uᵀ 로 비교)
    const std::pair<const char *, sg::Ellipsoid> ells[] = {
      {"linear", a.ellipsoid_linear}, {"angular", a.ellipsoid_angular},
      {"arm", *a.ellipsoid_arm}, {"wrist", *a.ellipsoid_wrist}};
    for (const auto & [key, e] : ells) {
      EXPECT_LT((ellipsoid_matrix(e) - mat(c["ellipsoids"][key])).norm(), 1e-9) << key;
      EXPECT_LT((e.radii - vec(c["radii"][key])).norm(), 1e-9) << key;
      EXPECT_NEAR(e.axes.determinant(), 1.0, 1e-9) << key;
    }

    // 기울기 (전진 차분이라 기구학의 반올림 차이가 1/eps 배로 커짐 → 1e-5)
    sg::Gradient grad = sg::index_gradient(robot(), q, sg::kEndLink, sg::kWristLink, 1e-5, a.indices);
    for (int k = 0; k < sg::kNumKinds; ++k) {
      EXPECT_LT((grad[k] - vec(c["gradient"][sg::kKindNames[k]])).norm(), 1e-5) << sg::kKindNames[k];
    }

    // /singularity/status 전체 (열쇠·순서·값)
    Json geometry = sg::arm_geometry(robot(), q, a.J);
    Json status = sg::build_status(a, q, qdot, grad, 1.0, sg::kWarnFactor, geometry);
    expect_json_near(c["status"], status, "status");
    // 다시 읽을 수 있는 JSON 글자열인지
    expect_json_near(status, Json::parse(status.dump()), "dump");
  }
}

TEST(Helpers, ProximityLevelAndEta)
{
  EXPECT_DOUBLE_EQ(sg::proximity(sg::kWrist, 0.05), 1.0);
  EXPECT_DOUBLE_EQ(sg::proximity(sg::kWrist, 0.5), 0.0);
  EXPECT_NEAR(sg::proximity(sg::kWrist, 0.2), 0.5, 1e-12);
  EXPECT_EQ(sg::level_of(std::nullopt), "safe");
  EXPECT_EQ(sg::level_of(0.0), "safe");
  EXPECT_EQ(sg::level_of(0.4), "caution");
  EXPECT_EQ(sg::level_of(1.0), "danger");
  EXPECT_FALSE(sg::time_to_limit(0.3, std::nullopt, 0.1).has_value());
  EXPECT_FALSE(sg::time_to_limit(0.3, 0.01, 0.1).has_value());     // 멀어지는 중
  EXPECT_FALSE(sg::time_to_limit(0.05, -0.01, 0.1).has_value());   // 이미 안쪽
  EXPECT_FALSE(sg::time_to_limit(0.5, -0.001, 0.1).has_value());   // 30초보다 멂
  EXPECT_NEAR(*sg::time_to_limit(0.3, -0.02, 0.1), 10.0, 1e-12);
  EXPECT_NEAR(sg::physical_value(sg::kWrist, 1.0), 90.0, 1e-12);
  EXPECT_NEAR(sg::physical_value(sg::kShoulder, 0.05), 0.05 * sg::kArmLength * 100, 1e-12);
  Eigen::VectorXd g(6);
  g << 0, 0.1, -0.3, 0, 0, 0;
  auto e = sg::escape_direction(g);
  ASSERT_TRUE(e.has_value());
  EXPECT_EQ(e->first, 3);
  EXPECT_EQ(e->second, -1);
  EXPECT_FALSE(sg::escape_direction(Eigen::VectorXd::Zero(6)).has_value());
}

TEST(Helpers, QuaternionOfRotation)
{
  for (const Eigen::Matrix3d & R : {
      Eigen::Matrix3d(Eigen::Matrix3d::Identity()),
      Eigen::Matrix3d(Eigen::AngleAxisd(3.0, Eigen::Vector3d(1, 2, 3).normalized()).toRotationMatrix()),
      Eigen::Matrix3d(Eigen::AngleAxisd(EIGEN_PI, Eigen::Vector3d::UnitY()).toRotationMatrix())})
  {
    auto q = sg::rotation_to_quaternion(R);
    Eigen::Quaterniond qe(q[3], q[0], q[1], q[2]);
    EXPECT_TRUE(qe.toRotationMatrix().isApprox(R, 1e-12));
  }
}

TEST(Json, DumpLooksLikePython)
{
  Json o = Json::object();
  o.set("a", 1.0);
  o.set("b", 0.1);
  o.set("c", 1e-5);
  o.set("d", Json());
  o.set("e", Json::array({1.5, -2.0}));
  o.set("f", "가\"나");
  o.set("g", 3);
  EXPECT_EQ(o.dump(), R"({"a": 1.0, "b": 0.1, "c": 1e-05, "d": null, "e": [1.5, -2.0], "f": "가\"나", "g": 3})");
  EXPECT_THROW(Json(std::nan("")).dump(), std::invalid_argument);
  Json p = Json::parse(R"( {"x": [1, 2.5e3, true, null], "y": "é"} )");
  EXPECT_EQ(p["x"][1].as_number(), 2500.0);
  EXPECT_TRUE(p["x"][0].is_int());
  EXPECT_FALSE(p["x"][1].is_int());
  EXPECT_TRUE(p["x"][2].as_bool());
  EXPECT_TRUE(p["x"][3].is_null());
  EXPECT_EQ(p["y"].as_string(), "\xc3\xa9");
  EXPECT_THROW(Json::parse("{"), std::runtime_error);
}
