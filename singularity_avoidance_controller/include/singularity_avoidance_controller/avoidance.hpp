// 특이점 회피 계산 — ROS 와 무관한 순수 계산 (Eigen 고정 크기만 써서 실시간 루프에서 메모리를 새로 잡지 않음)
//
// 한 주기 계산 (step):
//   1. 감쇠 최소제곱 (DLS):  q̇ = Jᵀ (J Jᵀ + λ² I)⁻¹ ẋ,  σmin < ε 일 때만 λ² = (1 − (σmin/ε)²) λmax²
//      (velocity_demo.py 와 같은 식. 특이점에서 관절 속도가 폭주하지 않게)
//   2. 지표 감속 (velocity damper): 특이점 지표 s (손목·팔꿈치·어깨, 0 이면 특이점) 가 영향 구간 [stop, influence] 에
//      들어오면 지표가 줄어드는 속도를 제한한다.  ṡ = ∇s · q̇ ≥ b(s)
//        b(s) = −k (s − stop)(influence − stop) / (influence − s)    stop < s < influence  (s → influence 에서 −∞: 제한 없음과 이어짐)
//        b(s) = escape_gain (stop − s)                                s ≤ stop  (기본 0: 더 들어가지만 않음)
//      → 연속 시간에서 s 는 stop 에 지수적으로 다가갈 뿐 넘지 않는다. 지키지 못하면 말단의 움직임이 명령에서 가장 덜
//      벗어나는 q̇ 로 고친다 (solve_constraints_in_task). 즉 '위험한 방향' 성분만 막고 나머지(안전한 방향)는 그대로 둔다.
//      관절 속도 기준으로 가장 조금 고치면 안 된다: 팔꿈치 지표는 J3 만 건드리므로 J3 만 줄고, 곧게 뻗으려고 J3 와 짝을
//      이루던 J2 는 그대로 남아 손이 명령에 없는 옆 방향으로 크게 휘둘린다.
//      M0609 에서 지표가 걸리는 관절은 손목 J5, 팔꿈치 J3, 어깨 J2·J3 이다. 팔꿈치와 어깨가 J3 에서 겹치므로
//      하나씩 차례로 고치면 나중 것이 먼저 것을 다시 깬다. 그래서 한꺼번에 푼다.
//      b(s) 만으로는 빠른 명령에서 늦다: 관절은 가속도 한계보다 빨리 줄지 못하는데, 영향 구간에 들어온 뒤에야 줄이기 시작한다.
//      그래서 영향 구간 밖에서도 남은 거리 안에 멈출 수 있는 속도(braking_bound)를 넘지 않게 한다.
//   3. 관절 위치 한계: 한계 + 여유 쪽으로 가는 속도를 남은 거리에 비례해, 그리고 그 거리 안에 멈출 수 있게 줄임 (2 와 함께 품)
//   4. 관절 속도 한계: 한 관절이라도 넘으면 전체를 같은 비율로 줄임 (방향 유지)
//   5. 관절 가속도 한계: 이전 주기 명령과의 차이를 모든 관절에서 같은 비율로 줄임 (관절마다 따로 자르면 출발·정지할 때
//      손이 옆으로 튄다). 줄인 뒤에도 2~4 가 지켜지도록 다시 한꺼번에 품 (solve_constraints).
//      모두 지킬 수 없으면 가속도 한계가 우선이고, 2 는 가능한 만큼만 지킨다
#pragma once

#include <array>
#include <cstdint>

#include <Eigen/Dense>

namespace singularity_avoidance
{

using Vector6d = Eigen::Matrix<double, 6, 1>;
using Matrix6d = Eigen::Matrix<double, 6, 6>;

// 지표 순서·임계값은 singularity_analysis(_cpp) 와 같음
constexpr int kNumKinds = 3;
enum Kind { kWrist = 0, kElbow = 1, kShoulder = 2 };
constexpr std::array<const char *, kNumKinds> kKindNames = {"wrist", "elbow", "shoulder"};
constexpr std::array<double, kNumKinds> kDefaultStop = {0.10, 0.10, 0.05};
constexpr double kArmLength = 0.411 + 0.368;   // 상완 + 전완 (m). 어깨 지표를 0~1 로 맞춤

using Indices = std::array<double, kNumKinds>;
using Gradients = std::array<Vector6d, kNumKinds>;

struct Params
{
  // 1. DLS
  double dls_epsilon = 0.05;      // σmin 이 이보다 작으면 감쇠를 켬
  double dls_lambda_max = 0.05;   // 최대 감쇠 계수
  // 2. 지표 감속
  std::array<bool, kNumKinds> avoid = {true, true, true};
  Indices stop = kDefaultStop;    // 이 지표 아래로는 들어가지 않음 (분석 패키지의 '특이점 근처' 경계)
  double influence_factor = 3.0;  // stop × 이 값부터 감속 시작 (분석 패키지 warn_factor 와 같은 뜻)
  double damper_gain = 2.0;       // k (1/s). 클수록 경계 가까이까지 빠르게 다가감
  double escape_gain = 0.0;       // stop 안쪽에 있을 때 벗어나는 속도 (1/s). 0 이면 명령이 없을 때 스스로 움직이지 않음
  // 3~5. 관절 한계 (rad, rad/s, rad/s²). 위치 한계가 없는 관절은 ±inf
  Vector6d lower = Vector6d::Constant(-1e9);
  Vector6d upper = Vector6d::Constant(1e9);
  Vector6d max_velocity = Vector6d::Constant(1.0);
  double position_margin = 0.05;  // 한계에서 이만큼 앞에서 멈춤
  double position_gain = 10.0;    // 한계 쪽 허용 속도 = gain × (남은 거리 − 여유)
  double max_acceleration = 0.0;  // 0 이하면 끔 (바로 멈출 수 있다고 보고 제동 거리도 따지지 않음)
};

// 비트 플래그 (Result::active)
enum Active : std::uint32_t
{
  kDlsActive = 1u << 0,
  kDamperWrist = 1u << 1,     // kDamperWrist << kind 로 씀
  kDamperElbow = 1u << 2,
  kDamperShoulder = 1u << 3,
  kPositionLimit = 1u << 4,
  kVelocityScaled = 1u << 5,
  kAccelLimited = 1u << 6,
};

struct Result
{
  Vector6d dq = Vector6d::Zero();        // 최종 관절 속도 명령 (rad/s)
  double sigma_min = 0;                  // J 의 최소 특이값
  double lambda = 0;                     // 쓴 감쇠 계수
  double velocity_scale = 1;             // 4 에서 곱한 비율 (1 = 줄이지 않음)
  std::array<double, kNumKinds> rate{};  // 최종 명령에서의 지표 변화 속도 ṡ = ∇s · q̇ (기울기가 없으면 0)
  std::uint32_t active = 0;              // Active 플래그
};

/// 말단 6x6 Jacobian 과 손목 중심 Jacobian 의 선속도 앞 3열(3x3) → 세 지표 (singularity_analysis_cpp 와 같은 식)
Indices singularity_indices(const Matrix6d & J_end, const Eigen::Matrix3d & J_wrist_linear);

/// 1. DLS. sigma_min·lambda 를 돌려줌
Vector6d damped_least_squares(const Matrix6d & J, const Vector6d & xdot, double epsilon, double lambda_max,
  double * sigma_min = nullptr, double * lambda = nullptr);

/// 관절 속도에 대한 제약:  lower ≤ q̇ ≤ upper,  g[i] · q̇ ≥ b[i]  (i < count)
struct Constraints
{
  Vector6d lower = Vector6d::Constant(-1e9);
  Vector6d upper = Vector6d::Constant(1e9);
  int count = 0;
  std::array<Vector6d, kNumKinds> g;
  std::array<double, kNumKinds> b{};
  std::array<int, kNumKinds> kind{};   // 어느 지표에서 온 제약인지
};

struct Solution
{
  Vector6d dq = Vector6d::Zero();
  std::uint32_t dampers = 0;   // 실제로 q̇ 를 바꾼 지표 제약 (kDamperWrist << kind)
  bool box_active = false;     // lower·upper 에 걸린 관절이 있는지
  int iterations = 0;
};

/// 모든 제약을 한꺼번에 지키면서 desired 에 가장 가까운 q̇ (작은 QP: min |q̇ − desired|²).
/// lower·upper 는 항상 지킨다. 지표 제약까지 모두 지킬 수 없으면 가능한 만큼만 지킨다. 메모리를 새로 잡지 않는다
Solution solve_constraints(const Vector6d & desired, const Constraints & c);

/// 제약에 맞게 고칠 때 관절이 desired 에서 벗어나는 양에 매기는 비용 (말단 1 m/s·1 rad/s 에 견준 관절 1 rad/s 의 크기).
/// 0 에 가까우면 손목 특이점 옆에서 J4·J6 을 반대로 크게 돌리는 것이 '손은 거의 그대로' 라 공짜가 되어 두 관절이 헛돌고,
/// 0.3 을 넘으면 관절 기준에 가까워져 손이 다시 휘둘린다. 0.1 은 M0609 에서 둘 다 일어나지 않는 값
constexpr double kJointCost = 0.1;

/// 같은 제약을 지키면서 말단의 움직임이 desired 에서 가장 덜 벗어나는 q̇:
///   min |J (q̇ − desired)|² + kJointCost² |q̇ − desired|²   (DLS 처럼 1 m/s 와 1 rad/s 를 같은 크기로 봄)
/// 이미 모두 지키면 desired 를 그대로 돌려준다. 되풀이 횟수 안에 덜 풀리면 제약을 조금 어길 수 있으므로 결과를
/// solve_constraints 에 한 번 더 넣어 쓴다. 메모리를 새로 잡지 않는다
Solution solve_constraints_in_task(const Vector6d & desired, const Constraints & c, const Matrix6d & J);

/// 지표마다 제약 ∇s · q̇ ≥ max(b(s), braking_bound) 를 추가 (둘 다 제한이 없으면 넣지 않음)
void add_damper_constraints(Constraints & c, const Indices & s, const Gradients & grads, const Params & p);

/// 2 의 하한 b(s). 영향 구간 밖이면 -inf
double damper_bound(double s, double stop, double influence, double gain, double escape_gain);

/// 경계·한계 앞에서 멈출 때 가속도 한계 중 이만큼만 쓴다고 보고 제동 거리를 잡음. 나머지는 도중에 기울기가 바뀌는 만큼의 여유
constexpr double kBrakeShare = 0.8;

/// 남은 거리 distance 안에서 멈출 수 있는 가장 빠른 속도 √(2 · kBrakeShare · a · distance). a 가 0 이하면 inf
double stoppable_speed(double distance, double max_acceleration);

/// 지표가 stop 에 닿기 전에 멈출 수 있는 가장 빠른 ṡ (0 이하). 제한이 없으면 -inf.
/// 지표는 관절각의 사인 모양이라(손목 |sin q5|, 팔꿈치 |sin(q3 − 오프셋)|) 남은 거리를 asin 으로 각으로 바꿔서 잼
double braking_bound(double s, double stop, const Vector6d & grad, double max_acceleration);

/// 지표 감속만 관절 속도 기준으로 따로 (관절 한계 없이). 고친 지표 종류를 비트(kDamperWrist << kind)로 돌려줌
std::uint32_t apply_dampers(Vector6d & dq, const Indices & s, const Gradients & grads, const Params & p);

/// 3. 관절 위치 한계. 고쳤으면 true
bool apply_position_limits(Vector6d & dq, const Vector6d & q, const Params & p);

/// 4. 관절 속도 한계. 곱한 비율을 돌려줌 (1 = 그대로)
double scale_to_velocity_limits(Vector6d & dq, const Vector6d & max_velocity);

/// 5. 관절 가속도 한계. 이전 명령에서 새 명령 쪽으로 곧게, 가장 많이 바뀌는 관절이 한계에 맞는 만큼만 감. 고쳤으면 true
bool apply_acceleration_limit(Vector6d & dq, const Vector6d & dq_prev, double max_acceleration, double dt);

/// 한 주기 전체. grads 는 needs_gradients 일 때만 필요 (없으면 nullptr → 2 를 건너뜀)
Result step(const Matrix6d & J, const Vector6d & xdot, const Vector6d & q, const Indices & s,
  const Gradients * grads, const Vector6d & dq_prev, double dt, const Params & p);

/// 기울기가 필요한지: 영향 구간 안에 들어왔거나, 최고 속도로 다가가면 남은 거리 안에 멈추지 못하는 지표가 있는지
bool needs_gradients(const Indices & s, const Params & p);

}  // namespace singularity_avoidance
