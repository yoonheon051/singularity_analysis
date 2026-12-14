#include "singularity_analysis_cpp/singularity.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace singularity
{

Ellipsoid ellipsoid(const Eigen::MatrixXd & J_part)
{
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(J_part, Eigen::ComputeFullU);
  Ellipsoid e;
  e.axes = svd.matrixU();
  e.radii = svd.singularValues().head<3>();
  if (e.axes.determinant() < 0) {e.axes.col(2) *= -1;}   // 오른손 좌표계로 (RViz 자세)
  return e;
}

Indices singularity_indices(const Eigen::MatrixXd & J_end, const Eigen::MatrixXd & J_wrist)
{
  Eigen::Matrix3d Z;
  Z << J_end.block<3, 1>(3, 3), J_end.block<3, 1>(3, 4), J_end.block<3, 1>(3, 5);
  double wrist = std::abs(Z.determinant());   // det[z4 z5 z6]

  Eigen::Vector3d c1 = J_wrist.block<3, 1>(0, 0), c2 = J_wrist.block<3, 1>(0, 1), c3 = J_wrist.block<3, 1>(0, 2);
  Eigen::Vector3d cross = c2.cross(c3);
  double norm_23 = c2.norm() * c3.norm();
  double elbow = norm_23 > 1e-12 ? cross.norm() / norm_23 : 0.0;
  double shoulder = cross.norm() > 1e-12
    ? std::abs(c1.dot(cross / cross.norm())) / kArmLength
    : c1.norm() / kArmLength;   // 팔꿈치가 완전히 특이하면 n 이 정해지지 않음
  return {wrist, elbow, shoulder};
}

std::vector<std::string> classify(const Indices & idx)
{
  std::vector<std::string> types;
  for (int k = 0; k < kNumKinds; ++k) {
    if (idx[k] < kLimits[k]) {types.push_back(kKindNames[k]);}
  }
  return types;
}

std::string label(const std::vector<std::string> & types)
{
  if (types.empty()) {return "normal";}
  std::string s = types[0];
  for (std::size_t i = 1; i < types.size(); ++i) {s += "+" + types[i];}
  return s;
}

Analysis analyze(const Kinematics & kin, const Eigen::VectorXd & q, const std::string & end,
  const std::optional<std::string> & wrist)
{
  Analysis a;
  a.J = kin.jacobian(q, end).leftCols(6);
  a.ellipsoid_linear = ellipsoid(a.J.topRows(3));
  a.ellipsoid_angular = ellipsoid(a.J.bottomRows(3));

  Eigen::JacobiSVD<Eigen::MatrixXd> svd(a.J);
  const Eigen::VectorXd s = svd.singularValues();
  a.sigma_min = s(s.size() - 1);
  a.condition_number = a.sigma_min > 0 ? s(0) / a.sigma_min : std::numeric_limits<double>::infinity();
  a.manipulability = std::sqrt(std::max((a.J * a.J.transpose()).determinant(), 0.0));

  if (wrist) {
    Eigen::MatrixXd J_wc = kin.jacobian(q, *wrist);
    a.indices = singularity_indices(a.J, J_wc);
    a.types = classify(*a.indices);
    // 분해 타원체: 팔(1~3축)이 손목 중심을 움직이는 선속도 / 손목(4~6축)이 손을 돌리는 각속도
    a.ellipsoid_arm = ellipsoid(J_wc.block(0, 0, 3, 3));
    a.ellipsoid_wrist = ellipsoid(a.J.block(3, 3, 3, 3));
  }
  return a;
}

double physical_value(int kind, double index)
{
  if (kind == kShoulder) {return index * kArmLength * 100.0;}
  constexpr double kPi = 3.14159265358979323846;   // M_PI 는 표준이 아니라서
  return std::asin(std::clamp(index, 0.0, 1.0)) * 180.0 / kPi;
}

double proximity(int kind, double index, double warn_factor)
{
  double limit = kLimits[kind];
  double warn = limit * warn_factor;
  return std::clamp((warn - index) / (warn - limit), 0.0, 1.0);
}

std::string level_of(std::optional<double> risk)
{
  if (!risk || *risk <= 0.0) {return "safe";}
  return *risk >= 1.0 ? "danger" : "caution";
}

Gradient index_gradient(const Kinematics & kin, const Eigen::VectorXd & q, const std::string & end,
  const std::string & wrist, double eps, const std::optional<Indices> & base)
{
  auto idx = [&](const Eigen::VectorXd & qq) {
      return singularity_indices(kin.jacobian(qq, end).leftCols(6), kin.jacobian(qq, wrist));
    };
  Indices b = base ? *base : idx(q);
  Gradient grad;
  for (auto & g : grad) {g = Eigen::VectorXd::Zero(q.size());}
  for (Eigen::Index i = 0; i < q.size(); ++i) {   // 전진 차분
    Eigen::VectorXd dq = q;
    dq(i) += eps;
    Indices moved = idx(dq);
    for (int k = 0; k < kNumKinds; ++k) {grad[k](i) = (moved[k] - b[k]) / eps;}
  }
  return grad;
}

std::optional<double> time_to_limit(double index, std::optional<double> rate, double limit, double horizon)
{
  if (!rate || *rate >= 0.0 || index <= limit) {return std::nullopt;}
  double eta = (index - limit) / -*rate;
  return eta <= horizon ? std::optional<double>(eta) : std::nullopt;
}

std::optional<std::pair<int, int>> escape_direction(const Eigen::VectorXd & grad)
{
  Eigen::Index j = 0;
  grad.cwiseAbs().maxCoeff(&j);   // 같은 값이면 앞쪽 (numpy argmax 와 같음)
  if (std::abs(grad(j)) < 1e-9) {return std::nullopt;}
  return std::make_pair(static_cast<int>(j) + 1, grad(j) > 0 ? 1 : -1);
}

Json arm_geometry(const Kinematics & kin, const Eigen::VectorXd & q, const Eigen::MatrixXd & J)
{
  for (const auto & name : kLinkNames) {
    if (!kin.has_link(name)) {return Json();}
  }
  Json joints = Json::array(), axes = Json::array();
  for (const auto & name : kLinkNames) {
    Eigen::Vector3d p = kin.position(q, name);
    joints.push(Json::array({p.x(), p.y(), p.z()}));
  }
  for (int i = 0; i < 6; ++i) {
    axes.push(Json::array({J(3, i), J(4, i), J(5, i)}));
  }
  Json g = Json::object();
  g.set("base", Json::array({0.0, 0.0, 0.0}));
  g.set("joints", joints);
  g.set("axes", axes);
  return g;
}

namespace
{
Json vec(const Eigen::VectorXd & v)
{
  return Json::array(std::vector<double>(v.data(), v.data() + v.size()));
}
}  // namespace

Json build_status(const Analysis & a, const Eigen::VectorXd & q, const std::optional<Eigen::VectorXd> & qdot,
  const std::optional<Gradient> & grad, std::optional<double> stamp, double warn_factor, const Json & geometry)
{
  Json kinds = Json::object();
  std::array<double, kNumKinds> prox{};
  std::array<std::optional<double>, kNumKinds> etas{};
  if (a.indices) {
    for (int k = 0; k < kNumKinds; ++k) {
      double index = (*a.indices)[k];
      double limit = kLimits[k];
      std::optional<double> rate;
      if (grad && qdot) {rate = (*grad)[k].dot(*qdot);}
      prox[k] = proximity(k, index, warn_factor);
      etas[k] = time_to_limit(index, rate, limit);
      Json escape;
      if (grad) {
        if (auto e = escape_direction((*grad)[k])) {
          escape = Json::object();
          escape.set("joint", e->first);
          escape.set("direction", e->second);
        }
      }
      Json kj = Json::object();
      kj.set("index", finite(index));
      kj.set("limit", limit);
      kj.set("proximity", prox[k]);
      kj.set("value", finite(physical_value(k, index)));
      kj.set("value_limit", physical_value(k, limit));
      kj.set("value_warn", physical_value(k, std::min(limit * warn_factor, 1.0)));
      kj.set("unit", kUnits[k]);
      kj.set("rate", rate ? finite(*rate) : std::nullopt);
      kj.set("eta", etas[k]);
      kj.set("escape", escape);
      kinds.set(kKindNames[k], kj);
    }
  }

  Json dominant, risk, joint_risk, joint_eta;
  std::optional<double> risk_value;
  if (a.indices) {
    int d = 0;
    for (int k = 1; k < kNumKinds; ++k) {
      if (prox[k] > prox[d]) {d = k;}   // 같으면 앞쪽 (Python max 와 같음)
    }
    dominant = kKindNames[d];
    risk_value = prox[d];
    risk = prox[d];

    std::array<double, 6> jr{};
    std::array<std::optional<double>, 6> je{};
    for (int k = 0; k < kNumKinds; ++k) {
      for (int j : kKindJoints[k]) {
        jr[j - 1] = std::max(jr[j - 1], prox[k]);
        if (etas[k]) {je[j - 1] = je[j - 1] ? std::min(*je[j - 1], *etas[k]) : *etas[k];}
      }
    }
    joint_risk = Json::array(std::vector<double>(jr.begin(), jr.end()));
    joint_eta = Json::array();
    for (const auto & e : je) {joint_eta.push(e);}
  }

  Json s = Json::object();
  s.set("stamp", stamp);
  s.set("q", vec(q));
  s.set("qdot", qdot ? vec(*qdot) : Json());
  s.set("type", label(a.types));
  s.set("level", level_of(risk_value));
  s.set("risk", risk);
  s.set("dominant", dominant);
  s.set("manipulability", finite(a.manipulability));
  s.set("condition_number", finite(a.condition_number));
  s.set("sigma_min", finite(a.sigma_min));
  s.set("warn_factor", warn_factor);
  s.set("kinds", kinds);
  s.set("joint_risk", joint_risk);
  s.set("joint_eta", joint_eta);
  s.set("geometry", geometry);
  return s;
}

std::array<double, 4> rotation_to_quaternion(const Eigen::Matrix3d & R)
{
  double tr = R.trace();
  if (tr > 0) {
    double s = std::sqrt(tr + 1.0) * 2;
    return {(R(2, 1) - R(1, 2)) / s, (R(0, 2) - R(2, 0)) / s, (R(1, 0) - R(0, 1)) / s, 0.25 * s};
  }
  Eigen::Index i = 0;
  R.diagonal().maxCoeff(&i);
  if (i == 0) {
    double s = std::sqrt(1.0 + R(0, 0) - R(1, 1) - R(2, 2)) * 2;
    return {0.25 * s, (R(0, 1) + R(1, 0)) / s, (R(0, 2) + R(2, 0)) / s, (R(2, 1) - R(1, 2)) / s};
  }
  if (i == 1) {
    double s = std::sqrt(1.0 + R(1, 1) - R(0, 0) - R(2, 2)) * 2;
    return {(R(0, 1) + R(1, 0)) / s, 0.25 * s, (R(1, 2) + R(2, 1)) / s, (R(0, 2) - R(2, 0)) / s};
  }
  double s = std::sqrt(1.0 + R(2, 2) - R(0, 0) - R(1, 1)) * 2;
  return {(R(0, 2) + R(2, 0)) / s, (R(1, 2) + R(2, 1)) / s, 0.25 * s, (R(1, 0) - R(0, 1)) / s};
}

}  // namespace singularity
