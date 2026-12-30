// 로봇 없이 회피 계산을 닫힌 루프로 돌려 보는 시뮬레이션 — singularity_analysis 의 velocity_demo.py 와 같은 상황
//   시작 자세 (0, -0.3, 1.2, 0, 0.3, 0) 에서 말단 방향은 그대로 두고 아래로 25 cm 를 5 cm/s 로 직선 이동.
//   이 경로는 q5 를 0 쪽으로 끌고 가서 손목 특이점을 지나간다.
//   매 순간 ẋ = 경로 속도 + 5 × (위치·자세 오차) 를 관절 속도로 바꿔 적분한다 (2 ms 간격).
#pragma once

#include <string>

#include "singularity_avoidance_controller/arm_kinematics.hpp"
#include "singularity_avoidance_controller/avoidance.hpp"

namespace singularity_avoidance
{

enum class Method { kInverse, kAvoidance };

struct LineSimResult
{
  double max_joint_speed = 0;     // rad/s
  double max_position_error = 0;  // mm
  double final_position_error = 0;  // mm
  double max_rotation_error = 0;  // deg
  Indices min_index{1e9, 1e9, 1e9};
  double final_q5 = 0;            // rad
  double max_lambda = 0;
  int steps = 0;
};

/// kInverse: q̇ = J⁻¹ ẋ (속도 제한 없음).  kAvoidance: step() 에 params 를 그대로 씀
LineSimResult simulate_line(ArmKinematics & kin, Method method, const Params & params,
  double distance = 0.25, double duration = 5.0, double dt = 0.002, double gain = 5.0);

struct TwistSimResult
{
  Indices min_index{1e9, 1e9, 1e9};
  double max_joint_speed = 0;         // rad/s
  double max_joint_acceleration = 0;  // rad/s²
  double min_limit_distance = 1e9;    // 관절 위치 한계까지 남은 거리의 최솟값 (rad)
  Vector6d final_q = Vector6d::Zero();
  // 손이 명령대로 움직였는지
  double max_twist_ratio = 0;         // |J q̇| / |ẋ| 의 최댓값. 1 이하면 손이 명령보다 크게 움직인 적이 없음
  double along = 0;                   // 명령한 직선 방향으로 간 거리 (mm). ẋ 에 직선 성분이 없으면 0
  double sideways = 0;                // 그 직선에서 옆으로 벗어난 거리의 최댓값 (mm)
  double rotation = 0;                // 처음 자세에서 돌아간 각 (deg)
};

/// q0 에서 일정한 말단 속도 명령 xdot 을 계속 주면서 step() 을 닫힌 루프로 적분
TwistSimResult simulate_twist(ArmKinematics & kin, const Vector6d & q0, const Vector6d & xdot, const Params & params,
  double duration = 1.5, double dt = 0.002);

/// M0609 URDF 관절 속도 한계 (rad/s)
Vector6d m0609_velocity_limits();

}  // namespace singularity_avoidance
