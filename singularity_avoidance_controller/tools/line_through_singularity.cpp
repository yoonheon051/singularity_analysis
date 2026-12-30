// 로봇 없이: 손목 특이점을 지나가는 직선 경로를 세 방법으로 따라가 보고 표로 비교 (velocity_demo.py 의 C++ 판 + 지표 감속)
//   ros2 run singularity_avoidance_controller line_through_singularity [URDF 또는 xacro]
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

#include "singularity_avoidance_controller/line_sim.hpp"

namespace sa = singularity_avoidance;

int main(int argc, char ** argv)
{
  std::string path = argc > 1 ? argv[1] : "";
  if (path.empty()) {
    std::fprintf(stderr, "사용: line_through_singularity <m0609.urdf.xacro 경로>\n");
    return 2;
  }
  std::ifstream f(path);
  if (!f) {
    std::fprintf(stderr, "파일을 열지 못함: %s\n", path.c_str());
    return 1;
  }
  std::stringstream ss;
  ss << f.rdbuf();
  sa::ArmKinematics kin(ss.str());

  sa::Params dls;   // DLS 만 (감속·한계 끔)
  dls.avoid = {false, false, false};
  dls.max_velocity = sa::Vector6d::Constant(1e9);
  sa::Params full;  // DLS + 지표 감속 + URDF 속도 한계
  full.max_velocity = sa::m0609_velocity_limits();

  struct Row { const char * name; sa::Method m; const sa::Params * p; };
  const Row rows[] = {
    {"역행렬 J^-1", sa::Method::kInverse, &dls},
    {"DLS", sa::Method::kAvoidance, &dls},
    {"DLS + 지표 감속 (이 컨트롤러)", sa::Method::kAvoidance, &full},
  };
  std::printf("| 방법 | 최대 관절 속도 (rad/s) | 최대 경로 오차 (mm) | 최대 자세 오차 (°) | 최소 손목 지표 | 끝 q5 (rad) |\n|---|---|---|---|---|---|\n");
  for (const auto & row : rows) {
    const auto r = sa::simulate_line(kin, row.m, *row.p);
    std::printf("| %s | %.2f | %.2f | %.2f | %.4f | %+.3f |\n", row.name, r.max_joint_speed, r.max_position_error,
      r.max_rotation_error, r.min_index[sa::kWrist], r.final_q5);
  }
  return 0;
}
