// 특이점 분석 계산 — Python 판 singularity_analysis/singularity.py · status.py 를 C++ (Eigen) 로 옮긴 것.
// 식과 상수는 Python 판과 같다. 유도는 docs/theory.md, 같은 값이 나오는지는 test/test_singularity.cpp 가
// Python 판이 만든 기준값(test/reference.json)과 비교해서 확인한다.
#pragma once

#include <array>
#include <cmath>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>

#include "singularity_analysis_cpp/json.hpp"
#include "singularity_analysis_cpp/kinematics.hpp"

namespace singularity
{

// ---- 상수 (singularity.py · status.py 와 같음) ----
inline const std::vector<std::string> kJointNames = {"joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"};
inline const std::vector<std::string> kLinkNames = {"link_1", "link_2", "link_3", "link_4", "link_5", "link_6"};
inline const std::string kWristLink = "link_5";   // 손목 중심 (joint_4·joint_5 원점이 같은 점)
inline const std::string kEndLink = "link_6";
constexpr double kArmLength = 0.411 + 0.368;      // 상완 + 전완 (m). 어깨 지표를 0~1 로 맞춤

constexpr int kNumKinds = 3;
enum Kind { kWrist = 0, kElbow = 1, kShoulder = 2 };
inline const std::array<std::string, kNumKinds> kKindNames = {"wrist", "elbow", "shoulder"};
constexpr std::array<double, kNumKinds> kLimits = {0.10, 0.10, 0.05};   // 이 아래면 그 특이점 '근처'
inline const std::array<std::string, kNumKinds> kUnits = {"deg", "deg", "cm"};
constexpr double kWarnFactor = 3.0;     // 근접도 0% 가 되는 지표 = 임계값 × 이 값
constexpr double kEtaHorizon = 30.0;    // 이보다 먼 도달 예상 시간(초)은 없음으로
// 각 특이점에서 자유도를 잃는 관절 (1~6)
inline const std::array<std::vector<int>, kNumKinds> kKindJoints = {{{4, 5, 6}, {2, 3}, {1}}};

using Indices = std::array<double, kNumKinds>;            // wrist, elbow, shoulder 순서
using Gradient = std::array<Eigen::VectorXd, kNumKinds>;  // 지표별 ∂지표/∂q

struct Ellipsoid
{
  Eigen::Matrix3d axes;      // 열 = 축 방향 (det = +1)
  Eigen::Vector3d radii;     // 큰 순서
};

struct Analysis
{
  Eigen::MatrixXd J;                  // 말단(link_6) 6x6 Jacobian
  double manipulability = 0;          // sqrt(det(J Jᵀ))
  double condition_number = 0;        // σmax / σmin (완전 특이면 inf)
  double sigma_min = 0;
  Ellipsoid ellipsoid_linear, ellipsoid_angular;
  std::optional<Indices> indices;     // 손목 링크가 없으면 없음
  std::vector<std::string> types;     // 근처에 있는 특이점 종류
  std::optional<Ellipsoid> ellipsoid_arm, ellipsoid_wrist;   // 분해 타원체 (손목 링크가 있을 때)
};

/// 3x6 Jacobian 부분 → 타원체 (SVD: 축 = U 의 열, 반지름 = 특이값)
Ellipsoid ellipsoid(const Eigen::MatrixXd & J_part);
/// 말단 6x6 Jacobian 과 손목 중심 Jacobian(앞 3열) → 세 지표 (0 에 가까울수록 그 특이점에 가까움)
Indices singularity_indices(const Eigen::MatrixXd & J_end, const Eigen::MatrixXd & J_wrist);
std::vector<std::string> classify(const Indices & idx);
/// 'normal' 또는 'wrist+elbow'
std::string label(const std::vector<std::string> & types);
/// 한 자세 종합 분석. wrist 가 비어 있으면 종류 분류·분해 타원체를 하지 않음
Analysis analyze(const Kinematics & kin, const Eigen::VectorXd & q, const std::string & end = kEndLink,
  const std::optional<std::string> & wrist = kWristLink);

// ---- 대시보드용: 물리량 · 근접도 · 도달 예상 시간 · 벗어나는 방향 ----
double physical_value(int kind, double index);   // 손목·팔꿈치: 도(°), 어깨: cm
double proximity(int kind, double index, double warn_factor = kWarnFactor);   // 0~1
std::string level_of(std::optional<double> risk);   // safe / caution / danger
Gradient index_gradient(const Kinematics & kin, const Eigen::VectorXd & q, const std::string & end = kEndLink,
  const std::string & wrist = kWristLink, double eps = 1e-5, const std::optional<Indices> & base = std::nullopt);
std::optional<double> time_to_limit(double index, std::optional<double> rate, double limit, double horizon = kEtaHorizon);
/// 지표를 가장 빨리 키우는 관절(1~6)과 방향(+1/-1). 기울기가 거의 0 이면 없음
std::optional<std::pair<int, int>> escape_direction(const Eigen::VectorXd & grad);

/// 대시보드 로봇팔 그림용 관절 원점·회전축. link_1~link_6 이 없으면 null
Json arm_geometry(const Kinematics & kin, const Eigen::VectorXd & q, const Eigen::MatrixXd & J);
/// /singularity/status JSON (status.py build_status 와 같은 열쇠·값)
Json build_status(const Analysis & a, const Eigen::VectorXd & q, const std::optional<Eigen::VectorXd> & qdot,
  const std::optional<Gradient> & grad, std::optional<double> stamp, double warn_factor, const Json & geometry);

/// 회전행렬 → (x, y, z, w) 쿼터니언 (RViz Marker 자세용)
std::array<double, 4> rotation_to_quaternion(const Eigen::Matrix3d & R);

/// 계산된 값이 유한하면 그대로, 아니면 없음 (JSON null)
inline std::optional<double> finite(double v)
{
  return std::isfinite(v) ? std::optional<double>(v) : std::nullopt;
}

}  // namespace singularity
