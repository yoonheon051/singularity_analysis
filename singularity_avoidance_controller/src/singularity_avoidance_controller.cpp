#include "singularity_avoidance_controller/singularity_avoidance_controller.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <urdf/model.h>

namespace singularity_avoidance_controller
{

namespace sa = singularity_avoidance;
using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::interface_configuration_type;
using Clock = std::chrono::steady_clock;

namespace
{

// 명령 나이를 재는 시계. ROS 시간(시뮬레이션 시간일 수 있음) 대신 벽시계를 써서 시계 종류가 섞이지 않게 한다
double seconds_since(Clock::time_point t)
{
  return std::chrono::duration<double>(Clock::now() - t).count();
}

/// package://패키지/경로 → 실제 경로
std::string resolve_path(const std::string & path)
{
  const std::string prefix = "package://";
  if (path.rfind(prefix, 0) != 0) {return path;}
  const auto rest = path.substr(prefix.size());
  const auto slash = rest.find('/');
  if (slash == std::string::npos) {throw std::runtime_error("package:// 경로가 이상합니다: " + path);}
  return ament_index_cpp::get_package_share_directory(rest.substr(0, slash)) + rest.substr(slash);
}

/// URDF 또는 xacro 파일 → URDF 글자열 (xacro 는 xacro 명령으로 처리. singularity_analysis_cpp 분석 노드와 같은 방식)
std::string read_urdf_file(const std::string & path)
{
  const std::string suffix = ".xacro";
  if (path.size() >= suffix.size() && path.compare(path.size() - suffix.size(), suffix.size(), suffix) == 0) {
    std::string quoted = "'";
    for (char ch : path) {quoted += ch == '\'' ? std::string("'\\''") : std::string(1, ch);}
    quoted += "'";
    std::unique_ptr<FILE, int (*)(FILE *)> pipe(popen(("xacro " + quoted + " 2>/dev/null").c_str(), "r"), pclose);
    std::string out;
    if (pipe) {
      std::array<char, 4096> buf{};
      std::size_t n;
      while ((n = fread(buf.data(), 1, buf.size(), pipe.get())) > 0) {out.append(buf.data(), n);}
    }
    if (out.find("<robot") != std::string::npos) {return out;}
    // xacro 가 없거나 실패하면 그대로 읽어 봄 (m0609.urdf.xacro 는 매크로 없는 일반 URDF)
  }
  std::ifstream f(path);
  if (!f) {throw std::runtime_error("URDF 파일을 열지 못했습니다: " + path);}
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

}  // namespace

SingularityAvoidanceController::SingularityAvoidanceController()
: controller_interface::ControllerInterface() {}

CallbackReturn SingularityAvoidanceController::on_init()
{
  try {
    auto_declare<std::vector<std::string>>("joints",
      {"joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"});
    auto_declare<std::string>("command_interface", "position");   // position 또는 velocity
    auto_declare<std::string>("robot_description", "");           // 비우면 urdf_file → controller_manager (Jazzy~)
    auto_declare<std::string>("urdf_file", "");                   // 경로 또는 package://, .xacro 가능
    auto_declare<std::string>("end_link", "link_6");
    auto_declare<std::string>("wrist_link", "link_5");
    auto_declare<double>("command_timeout", 0.2);
    auto_declare<double>("state_publish_rate", 50.0);
    auto_declare<double>("dls_epsilon", 0.05);
    auto_declare<double>("dls_lambda_max", 0.05);
    auto_declare<std::vector<std::string>>("avoid", {"wrist", "elbow", "shoulder"});
    auto_declare<std::vector<double>>("stop_indices", {sa::kDefaultStop[0], sa::kDefaultStop[1], sa::kDefaultStop[2]});
    auto_declare<double>("influence_factor", 3.0);
    auto_declare<double>("damper_gain", 2.0);
    auto_declare<double>("escape_gain", 0.0);
    auto_declare<std::vector<double>>("max_joint_velocity", std::vector<double>{});   // 비우면 URDF 한계 × 아래 비율
    auto_declare<double>("velocity_limit_factor", 0.25);   // 처음엔 URDF 최고 속도의 1/4 만 씀
    auto_declare<double>("position_margin", 0.05);
    auto_declare<double>("position_gain", 10.0);
    auto_declare<double>("max_joint_acceleration", 5.0);
  } catch (const std::exception & e) {
    fprintf(stderr, "singularity_avoidance_controller: 매개변수 선언 실패: %s\n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration SingularityAvoidanceController::command_interface_configuration() const
{
  InterfaceConfiguration cfg{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & j : joints_) {cfg.names.push_back(j + "/" + command_interface_);}
  return cfg;
}

InterfaceConfiguration SingularityAvoidanceController::state_interface_configuration() const
{
  InterfaceConfiguration cfg{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & j : joints_) {cfg.names.push_back(j + "/position");}
  return cfg;
}

std::string SingularityAvoidanceController::load_robot_description()
{
  const auto desc = get_node()->get_parameter("robot_description").as_string();
  if (!desc.empty()) {return desc;}
  const auto file = get_node()->get_parameter("urdf_file").as_string();
  if (!file.empty()) {return read_urdf_file(resolve_path(file));}
  return description_from_manager(*this, 0);
}

bool SingularityAvoidanceController::read_parameters()
{
  auto node = get_node();
  auto logger = node->get_logger();

  joints_ = node->get_parameter("joints").as_string_array();
  command_interface_ = node->get_parameter("command_interface").as_string();
  if (joints_.size() != 6) {
    RCLCPP_ERROR(logger, "joints 는 6개여야 합니다 (%zu개)", joints_.size());
    return false;
  }
  if (command_interface_ != "position" && command_interface_ != "velocity") {
    RCLCPP_ERROR(logger, "command_interface 는 position 또는 velocity: '%s'", command_interface_.c_str());
    return false;
  }
  position_mode_ = command_interface_ == "position";
  command_timeout_ = node->get_parameter("command_timeout").as_double();
  state_publish_rate_ = node->get_parameter("state_publish_rate").as_double();

  auto & p = params_;
  p = sa::Params{};
  p.dls_epsilon = node->get_parameter("dls_epsilon").as_double();
  p.dls_lambda_max = node->get_parameter("dls_lambda_max").as_double();
  const auto avoid = node->get_parameter("avoid").as_string_array();
  for (int k = 0; k < sa::kNumKinds; ++k) {
    p.avoid[k] = std::find(avoid.begin(), avoid.end(), sa::kKindNames[k]) != avoid.end();
  }
  const auto stop = node->get_parameter("stop_indices").as_double_array();
  if (stop.size() != sa::kNumKinds) {
    RCLCPP_ERROR(logger, "stop_indices 는 [손목, 팔꿈치, 어깨] 3개여야 합니다");
    return false;
  }
  for (int k = 0; k < sa::kNumKinds; ++k) {p.stop[k] = stop[k];}
  p.influence_factor = node->get_parameter("influence_factor").as_double();
  p.damper_gain = node->get_parameter("damper_gain").as_double();
  p.escape_gain = node->get_parameter("escape_gain").as_double();
  p.position_margin = node->get_parameter("position_margin").as_double();
  p.position_gain = node->get_parameter("position_gain").as_double();
  p.max_acceleration = node->get_parameter("max_joint_acceleration").as_double();
  if (p.influence_factor <= 1.0 || p.damper_gain <= 0 || p.dls_epsilon < 0 || p.dls_lambda_max < 0) {
    RCLCPP_ERROR(logger, "influence_factor > 1, damper_gain > 0, dls_* ≥ 0 이어야 합니다");
    return false;
  }
  return true;
}

CallbackReturn SingularityAvoidanceController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  auto logger = node->get_logger();
  if (!read_parameters()) {return CallbackReturn::ERROR;}

  // 기구학
  std::string urdf;
  try {
    urdf = load_robot_description();
    if (urdf.empty()) {
      RCLCPP_ERROR(logger, "로봇 모델이 없습니다. robot_description 또는 urdf_file 매개변수를 주세요");
      return CallbackReturn::ERROR;
    }
    kin_ = std::make_unique<sa::ArmKinematics>(urdf, node->get_parameter("end_link").as_string(),
        node->get_parameter("wrist_link").as_string());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger, "기구학 모델을 만들지 못했습니다: %s", e.what());
    return CallbackReturn::ERROR;
  }
  if (kin_->joint_names() != joints_) {
    std::string chain;
    for (const auto & n : kin_->joint_names()) {chain += n + " ";}
    RCLCPP_ERROR(logger, "joints 가 URDF 사슬의 관절 순서와 다릅니다. URDF: %s", chain.c_str());
    return CallbackReturn::ERROR;
  }

  // 관절 한계 (URDF)
  urdf::Model model;
  if (!model.initString(urdf)) {
    RCLCPP_ERROR(logger, "URDF 를 읽지 못했습니다 (관절 한계)");
    return CallbackReturn::ERROR;
  }
  const auto max_vel = node->get_parameter("max_joint_velocity").as_double_array();
  const double factor = node->get_parameter("velocity_limit_factor").as_double();
  if (!max_vel.empty() && max_vel.size() != 6) {
    RCLCPP_ERROR(logger, "max_joint_velocity 는 비우거나 6개여야 합니다");
    return CallbackReturn::ERROR;
  }
  for (int i = 0; i < 6; ++i) {
    auto joint = model.getJoint(joints_[i]);
    const bool limited = joint && joint->limits && joint->type != urdf::Joint::CONTINUOUS;
    params_.lower(i) = limited ? joint->limits->lower : -1e9;
    params_.upper(i) = limited ? joint->limits->upper : 1e9;
    double v = max_vel.empty() ? (joint && joint->limits ? joint->limits->velocity * factor : 0.0) : max_vel[i];
    if (!(v > 0)) {
      RCLCPP_ERROR(logger, "%s 의 최고 속도를 정할 수 없습니다 (URDF limit velocity 또는 max_joint_velocity)",
        joints_[i].c_str());
      return CallbackReturn::ERROR;
    }
    params_.max_velocity(i) = v;
  }

  // 명령 구독 (실시간이 아닌 스레드) → RealtimeBuffer 로 update 에 넘김
  reference_.writeFromNonRT(std::shared_ptr<Reference>());
  reference_sub_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
    "~/reference", rclcpp::SystemDefaultsQoS(),
    [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
      auto ref = std::make_shared<Reference>();
      const auto & l = msg->twist.linear;
      const auto & a = msg->twist.angular;
      ref->twist << l.x, l.y, l.z, a.x, a.y, a.z;
      if (!ref->twist.allFinite()) {return;}
      ref->received = Clock::now();
      reference_.writeFromNonRT(ref);
    });

  state_pub_raw_ = node->create_publisher<std_msgs::msg::Float64MultiArray>("~/state", rclcpp::SystemDefaultsQoS());
  state_pub_ = std::make_unique<StatePublisher>(state_pub_raw_);
  state_pub_->lock();
  state_pub_->msg_.data.assign(kStateLayout.size(), 0.0);
  state_pub_->msg_.layout.dim.resize(1);
  state_pub_->msg_.layout.dim[0].label = "index_wrist,index_elbow,index_shoulder,rate_wrist,rate_elbow,rate_shoulder,"
    "sigma_min,lambda,velocity_scale,active_flags,command_age,dq_1..dq_6";
  state_pub_->msg_.layout.dim[0].size = static_cast<uint32_t>(kStateLayout.size());
  state_pub_->msg_.layout.dim[0].stride = static_cast<uint32_t>(kStateLayout.size());
  state_pub_->unlock();

  std::string avoid;
  for (int k = 0; k < sa::kNumKinds; ++k) {
    if (params_.avoid[k]) {avoid += std::string(sa::kKindNames[k]) + " ";}
  }
  RCLCPP_INFO(logger, "설정 완료: %s 명령, 루트 '%s', 피하는 특이점: %s, 최고 속도 %.2f~%.2f rad/s",
    command_interface_.c_str(), kin_->root_link().c_str(), avoid.empty() ? "(없음)" : avoid.c_str(),
    params_.max_velocity.minCoeff(), params_.max_velocity.maxCoeff());
  return CallbackReturn::SUCCESS;
}

CallbackReturn SingularityAvoidanceController::on_activate(const rclcpp_lifecycle::State &)
{
  auto logger = get_node()->get_logger();
  // 빌린 인터페이스의 순서에 기대지 않고 이름으로 찾음
  auto find = [](const auto & interfaces, const std::string & name) {
      for (std::size_t i = 0; i < interfaces.size(); ++i) {
        if (interfaces[i].get_name() == name) {return static_cast<int>(i);}
      }
      return -1;
    };
  state_index_.assign(6, -1);
  command_index_.assign(6, -1);
  for (int i = 0; i < 6; ++i) {
    state_index_[i] = find(state_interfaces_, joints_[i] + "/position");
    command_index_[i] = find(command_interfaces_, joints_[i] + "/" + command_interface_);
    if (state_index_[i] < 0 || command_index_[i] < 0) {
      RCLCPP_ERROR(logger, "%s 의 인터페이스를 받지 못했습니다", joints_[i].c_str());
      return CallbackReturn::ERROR;
    }
  }
  for (int i = 0; i < 6; ++i) {
    q_cmd_(i) = state_interfaces_[state_index_[i]].get_value();
  }
  if (!q_cmd_.allFinite()) {
    RCLCPP_ERROR(logger, "관절 위치가 아직 없습니다 (NaN)");
    return CallbackReturn::ERROR;
  }
  dq_prev_.setZero();
  reference_.writeFromNonRT(std::shared_ptr<Reference>());   // 켜기 전에 받아 둔 명령은 버림
  const auto s = kin_->indices(q_cmd_);
  RCLCPP_INFO(logger, "켜짐. 지금 지표 손목 %.3f 팔꿈치 %.3f 어깨 %.3f", s[0], s[1], s[2]);
  return CallbackReturn::SUCCESS;
}

CallbackReturn SingularityAvoidanceController::on_deactivate(const rclcpp_lifecycle::State &)
{
  if (!position_mode_) {
    for (int i = 0; i < 6 && i < static_cast<int>(command_index_.size()); ++i) {
      if (command_index_[i] >= 0) {command_interfaces_[command_index_[i]].set_value(0.0);}
    }
  }
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type SingularityAvoidanceController::update(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  // 1. 말단 속도 명령 (오래되면 0 = 멈춤)
  Vector6d xdot = Vector6d::Zero();
  double age = std::numeric_limits<double>::infinity();
  const auto ref = *reference_.readFromRT();
  if (ref) {
    age = seconds_since(ref->received);
    if (age <= command_timeout_) {xdot = ref->twist;}
  }

  // 2. 관절 위치. position 명령이면 마지막 명령을 기준으로 적분 (측정값 지연으로 명령이 처지지 않게)
  Vector6d q;
  for (int i = 0; i < 6; ++i) {q(i) = state_interfaces_[state_index_[i]].get_value();}
  if (!q.allFinite()) {
    if (!position_mode_) {
      for (int i = 0; i < 6; ++i) {command_interfaces_[command_index_[i]].set_value(0.0);}
    }
    return controller_interface::return_type::OK;   // 위치 명령이면 마지막 명령을 그대로 둠
  }
  const Vector6d q_base = position_mode_ ? q_cmd_ : q;

  // 3. Jacobian · 지표 · (영향 구간이면) 기울기
  sa::Matrix6d J;
  Eigen::Matrix3d Jw;
  kin_->jacobians(q_base, J, Jw);
  const sa::Indices s = sa::singularity_indices(J, Jw);
  sa::Gradients grads;
  const bool need_grad = sa::needs_gradients(s, params_);
  if (need_grad) {kin_->gradients(q_base, s, grads);}

  // 4. 회피 계산
  double dt = period.seconds();
  if (!(dt > 0.0) || dt > 0.5) {dt = 0.0;}   // 주기가 이상하면 이번엔 움직이지 않음
  const sa::Result r = sa::step(J, xdot, q_base, s, need_grad ? &grads : nullptr, dq_prev_, dt, params_);
  const Vector6d dq = dt > 0.0 ? r.dq : Vector6d::Zero();

  // 5. 명령
  if (position_mode_) {
    q_cmd_ += dq * dt;
    for (int i = 0; i < 6; ++i) {command_interfaces_[command_index_[i]].set_value(q_cmd_(i));}
  } else {
    for (int i = 0; i < 6; ++i) {command_interfaces_[command_index_[i]].set_value(dq(i));}
  }
  dq_prev_ = dq;

  // 6. 상태 발행
  if (state_publish_rate_ > 0 && state_pub_ && state_pub_->trylock()) {
    const auto now = Clock::now();
    if (std::chrono::duration<double>(now - last_state_publish_).count() >= 1.0 / state_publish_rate_) {
      last_state_publish_ = now;
      auto & d = state_pub_->msg_.data;
      std::size_t n = 0;
      for (int k = 0; k < sa::kNumKinds; ++k) {d[n++] = s[k];}
      for (int k = 0; k < sa::kNumKinds; ++k) {d[n++] = r.rate[k];}
      d[n++] = r.sigma_min;
      d[n++] = r.lambda;
      d[n++] = r.velocity_scale;
      d[n++] = static_cast<double>(r.active);
      d[n++] = std::isfinite(age) ? age : -1.0;
      for (int i = 0; i < 6; ++i) {d[n++] = dq(i);}
      state_pub_->unlockAndPublish();
    } else {
      state_pub_->unlock();
    }
  }
  return controller_interface::return_type::OK;
}

}  // namespace singularity_avoidance_controller

PLUGINLIB_EXPORT_CLASS(
  singularity_avoidance_controller::SingularityAvoidanceController, controller_interface::ControllerInterface)
