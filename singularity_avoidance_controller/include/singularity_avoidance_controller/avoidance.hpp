// 특이점 회피 계산 — ROS 와 무관한 순수 계산 (Eigen 고정 크기만 써서 실시간 루프에서 메모리를 새로 잡지 않음)
//
// 한 주기 계산 (step):
//   1. 감쇠 최소제곱 (DLS):  q̇ = Jᵀ (J Jᵀ + λ² I)⁻¹ ẋ,  σmin < ε 일 때만 λ² = (1 − (σmin/ε)²) λmax²
//      (velocity_demo.py 와 같은 식. 특이점에서 관절 속도가 폭주하지 않게)
//   2. 지표 감속 (velocity damper): 특이점 지표 s (손목·팔꿈치·어깨, 0 이면 특이점) 가 영향 구간 [stop, influence] 에
//      들어오면 지표가 줄어드는 속도를 제한한다.  ṡ = ∇s · q̇ ≥ b(s)
//        b(s) = −k (s − stop)(influence − stop) / (influence − s)    stop < s < influence  (s → influence 에서 −∞: 제한 없음과 이어짐)
//        b(s) = escape_gain (stop − s)                                s ≤ stop  (기본 0: 더 들어가지만 않음)
//      → 연속 시간에서 s 는 stop 에 지수적으로 다가갈 뿐 넘지 않는다. 지키지 못하면 q̇ 를 ∇s 방향으로 가장 조금 고친다.
//      즉 '위험한 방향' 성분만 막고 나머지(안전한 방향)는 그대로 둔다.
//      M0609 에서 지표가 걸리는 관절은 손목 J5, 팔꿈치 J3, 어깨 J2·J3 이다. 팔꿈치와 어깨가 J3 에서 겹치므로
//      하나씩 차례로 고치면 나중 것이 먼저 것을 다시 깬다. 그래서 solve_constraints 로 한꺼번에 푼다.
//   3. 관절 위치 한계: 한계 + 여유 쪽으로 가는 속도를 남은 거리에 비례해 줄임 (2 와 함께 품)
//   4. 관절 속도 한계: 한 관절이라도 넘으면 전체를 같은 비율로 줄임 (방향 유지)
//   5. 관절 가속도 한계: 이전 주기 명령과의 차이를 제한. 자른 뒤에도 2~4 가 지켜지도록 다시 한꺼번에 품.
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
  double max_acceleration = 0.0;  // 0 이하면 끔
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

/// 영향 구간 안의 지표마다 제약 ∇s · q̇ ≥ b(s) 를 추가
void add_damper_constraints(Constraints & c, const Indices & s, const Gradients & grads, const Params & p);

/// 2 의 하한 b(s). 영향 구간 밖이면 -inf
double damper_bound(double s, double stop, double influence, double gain, double escape_gain);

/// 2. 지표 감속만 따로 (관절 한계 없이). 고친 지표 종류를 비트(kDamperWrist << kind)로 돌려줌
std::uint32_t apply_dampers(Vector6d & dq, const Indices & s, const Gradients & grads, const Params & p);

/// 3. 관절 위치 한계. 고쳤으면 true
bool apply_position_limits(Vector6d & dq, const Vector6d & q, const Params & p);

/// 4. 관절 속도 한계. 곱한 비율을 돌려줌 (1 = 그대로)
double scale_to_velocity_limits(Vector6d & dq, const Vector6d & max_velocity);

/// 5. 관절 가속도 한계. 고쳤으면 true
bool apply_acceleration_limit(Vector6d & dq, const Vector6d & dq_prev, double max_acceleration, double dt);

/// 한 주기 전체. grads 는 영향 구간 안의 지표가 있을 때만 필요 (없으면 nullptr → 2 를 건너뜀)
Result step(const Matrix6d & J, const Vector6d & xdot, const Vector6d & q, const Indices & s,
  const Gradients * grads, const Vector6d & dq_prev, double dt, const Params & p);

/// 영향 구간 안에 들어온 (기울기가 필요한) 지표가 있는지
bool needs_gradients(const Indices & s, const Params & p);

}  // namespace singularity_avoidance
