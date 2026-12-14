// 분석 계산 시간 재기 (C++ 판). bench_python.py 와 같은 자세·같은 단계를 재고, 결과를 JSON 한 줄로 출력한다.
//
//   ros2 run singularity_analysis_cpp bench_analysis <URDF 파일> [반복 수]
//
// 단계 (분석 노드가 /joint_states 한 개마다 하는 계산과 같음)
//   analyze   : Jacobian·SVD·지표·타원체          (관절 메시지마다)
//   gradient  : 지표 기울기 (전진 차분, Jacobian 12번 더)   (/singularity/status 를 낼 때)
//   geometry  : 대시보드 로봇팔 그림용 순기구학        (상동)
//   status    : 상태 dict 만들기 + JSON 글자열          (상동)
//   total     : 위 네 단계를 한 번에
#include <chrono>
#include <cstdio>
#include <fstream>
#include <functional>
#include <sstream>
#include <string>
#include <vector>

#include "singularity_analysis_cpp/json.hpp"
#include "singularity_analysis_cpp/kinematics.hpp"
#include "singularity_analysis_cpp/singularity.hpp"

namespace sg = singularity;
using singularity::Json;
using Clock = std::chrono::steady_clock;

namespace
{
// 시간 재는 자세: 보통 · 손목/팔꿈치 특이점 근처 · 어깨 특이점 근처 (bench_python.py 와 같음)
const std::vector<std::vector<double>> kPoses = {
  {0, -0.3, 1.2, 0, 1.0, 0},
  {0, -0.3, 1.2, 0, 0.05, 0},
  {0, 0.5, 0.05, 0, 1.0, 0},
  {0, 0.4, -0.85, 0, 1.0, 0},
};

volatile double g_sink = 0;   // 최적화로 계산이 사라지지 않게

/// fn 을 poses × iters 번 돌려 한 번 평균 시간(µs). 처음 몇 번은 데우기로 버린다
double time_us(int iters, const std::function<double(const Eigen::VectorXd &)> & fn,
  const std::vector<Eigen::VectorXd> & poses)
{
  for (int w = 0; w < 20; ++w) {g_sink = g_sink + fn(poses[w % poses.size()]);}
  auto t0 = Clock::now();
  for (int i = 0; i < iters; ++i) {
    for (const auto & q : poses) {g_sink = g_sink + fn(q);}
  }
  double sec = std::chrono::duration<double>(Clock::now() - t0).count();
  return sec * 1e6 / (static_cast<double>(iters) * poses.size());
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::fprintf(stderr, "사용법: %s <URDF 파일> [반복 수]\n", argv[0]);
    return 2;
  }
  int iters = argc > 2 ? std::stoi(argv[2]) : 2000;
  std::ifstream f(argv[1]);
  if (!f) {
    std::fprintf(stderr, "URDF 파일을 열지 못했습니다: %s\n", argv[1]);
    return 2;
  }
  std::stringstream ss;
  ss << f.rdbuf();
  sg::Kinematics kin(ss.str());

  std::vector<Eigen::VectorXd> poses;
  for (const auto & p : kPoses) {poses.push_back(Eigen::Map<const Eigen::VectorXd>(p.data(), 6));}
  Eigen::VectorXd qdot(6);
  qdot << 0.02, -0.03, 0.05, 0.01, -0.04, 0.02;

  // 단계별 입력은 미리 계산해 두고 그 단계만 잰다
  std::vector<sg::Analysis> pre;
  std::vector<sg::Gradient> pre_grad;
  std::vector<Json> pre_geom;
  for (const auto & q : poses) {
    pre.push_back(sg::analyze(kin, q));
    pre_grad.push_back(sg::index_gradient(kin, q, sg::kEndLink, sg::kWristLink, 1e-5, pre.back().indices));
    pre_geom.push_back(sg::arm_geometry(kin, q, pre.back().J));
  }
  auto index_of = [&](const Eigen::VectorXd & q) {
      for (std::size_t i = 0; i < poses.size(); ++i) {
        if (&poses[i] == &q) {return i;}
      }
      return std::size_t{0};
    };

  double analyze = time_us(iters, [&](const Eigen::VectorXd & q) {
        return sg::analyze(kin, q).manipulability;
      }, poses);
  double gradient = time_us(iters, [&](const Eigen::VectorXd & q) {
        return sg::index_gradient(kin, q, sg::kEndLink, sg::kWristLink, 1e-5, pre[index_of(q)].indices)[0](0);
      }, poses);
  double geometry = time_us(iters, [&](const Eigen::VectorXd & q) {
        return static_cast<double>(sg::arm_geometry(kin, q, pre[index_of(q)].J).size());
      }, poses);
  double status = time_us(iters, [&](const Eigen::VectorXd & q) {
        std::size_t i = index_of(q);
        return static_cast<double>(
          sg::build_status(pre[i], q, qdot, pre_grad[i], 1.0, sg::kWarnFactor, pre_geom[i]).dump().size());
      }, poses);
  double total = time_us(iters, [&](const Eigen::VectorXd & q) {
        sg::Analysis a = sg::analyze(kin, q);
        auto grad = sg::index_gradient(kin, q, sg::kEndLink, sg::kWristLink, 1e-5, a.indices);
        Json geom = sg::arm_geometry(kin, q, a.J);
        return static_cast<double>(sg::build_status(a, q, qdot, grad, 1.0, sg::kWarnFactor, geom).dump().size());
      }, poses);

  Json out = Json::object();
  out.set("impl", "cpp");
  out.set("iterations", iters * static_cast<int>(poses.size()));
  out.set("analyze_us", analyze);
  out.set("gradient_us", gradient);
  out.set("geometry_us", geometry);
  out.set("status_us", status);
  out.set("total_us", total);
  std::printf("%s\n", out.dump().c_str());
  return 0;
}
