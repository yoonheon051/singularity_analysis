// ros2_control 컨트롤러: 말단 속도(Twist) 명령 → 특이점을 피하는 관절 명령
//
//   ~/reference (geometry_msgs/TwistStamped)  base(루트 링크) 좌표계, 기준점 = end_link 원점
//        │  command_timeout 동안 새 명령이 없으면 0 으로 봄 (멈춤)
//        ▼
//   [update, 제어 주기마다]  관절 위치 → Jacobian → 세 지표 → DLS → 지표 감속 → 관절 한계 (avoidance.hpp)
//        │
//        ▼  command_interface 가 position 이면 q_cmd += q̇·dt, velocity 이면 q̇ 그대로
//   joint_1..6 명령 인터페이스
//
//   ~/state (std_msgs/Float64MultiArray, state_publish_rate 로) — 순서는 kStateLayout
#pragma once

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#if __has_include(<realtime_tools/realtime_buffer.hpp>)
#include <realtime_tools/realtime_buffer.hpp>
#else
#include <realtime_tools/realtime_buffer.h>
#endif
#if __has_include(<realtime_tools/realtime_publisher.hpp>)
#include <realtime_tools/realtime_publisher.hpp>
#else
#include <realtime_tools/realtime_publisher.h>
#endif

#include "singularity_avoidance_controller/arm_kinematics.hpp"
#include "singularity_avoidance_controller/avoidance.hpp"

namespace singularity_avoidance_controller
{

using singularity_avoidance::Vector6d;

/// ~/state 배열의 칸 이름 (README 에도 같은 표)
inline const std::vector<std::string> kStateLayout = {
  "index_wrist", "index_elbow", "index_shoulder",
  "rate_wrist", "rate_elbow", "rate_shoulder",
  "sigma_min", "lambda", "velocity_scale", "active_flags", "command_age",
  "dq_1", "dq_2", "dq_3", "dq_4", "dq_5", "dq_6",
};

class SingularityAvoidanceController : public controller_interface::ControllerInterface
{
public:
  SingularityAvoidanceController();

  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Reference
  {
    Vector6d twist = Vector6d::Zero();
    std::chrono::steady_clock::time_point received;   // 받은 시각 (헤더 stamp 는 비어 있는 경우가 많아 받은 시각으로 판단)
  };

  std::string load_robot_description();
  bool read_parameters();

  // ROS2 Jazzy 부터 컨트롤러가 controller_manager 의 robot_description 을 받는다 (get_robot_description).
  // Humble 에는 없어서, 있을 때만 쓰도록 오버로드로 고른다
  template<typename C>
  static auto description_from_manager(C & c, int) -> decltype(std::string(c.get_robot_description()))
  {
    return std::string(c.get_robot_description());
  }
  template<typename C>
  static std::string description_from_manager(C &, long) {return "";}

  // 매개변수
  std::vector<std::string> joints_;
  std::string command_interface_ = "position";
  bool position_mode_ = true;
  double command_timeout_ = 0.2;
  double state_publish_rate_ = 50.0;
  singularity_avoidance::Params params_;

  // 실행 중 상태
  std::unique_ptr<singularity_avoidance::ArmKinematics> kin_;
  std::vector<int> state_index_, command_index_;   // joints_ 순서 → 빌린 인터페이스 위치
  Vector6d q_cmd_ = Vector6d::Zero();
  Vector6d dq_prev_ = Vector6d::Zero();
  std::chrono::steady_clock::time_point last_state_publish_{};

  realtime_tools::RealtimeBuffer<std::shared_ptr<Reference>> reference_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr reference_sub_;
  using StatePublisher = realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr state_pub_raw_;
  std::unique_ptr<StatePublisher> state_pub_;
};

}  // namespace singularity_avoidance_controller
