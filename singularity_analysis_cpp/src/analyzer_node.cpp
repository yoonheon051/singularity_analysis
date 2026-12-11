// M0609 특이점 실시간 분석 노드 (C++) — Python 판 m0609_ros_analyzer.py 와 같은 입출력
//
//   ros2 run singularity_analysis_cpp analyzer
//   ros2 launch singularity_analysis analysis.launch.py impl:=cpp
//
// 받는 것:  /joint_states (sensor_msgs/JointState), /robot_description (std_msgs/String, transient local)
// 내는 것:  /singularity/{manipulability,condition_number,sigma_min} (Float64), /singularity/type (String),
//          /singularity/status (String, JSON), /manipulability_ellipsoid (MarkerArray), CSV (results_dir)
// 파라미터: results_dir, joint_states_topic, robot_description_topic, urdf_file, status_rate_hz, warn_factor
// 로봇에 명령을 보내지 않는다 (관절값을 읽기만 함).
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "singularity_analysis_cpp/kinematics.hpp"
#include "singularity_analysis_cpp/singularity.hpp"

namespace fs = std::filesystem;
using singularity::Json;

namespace
{
constexpr char kEllipsoidTopic[] = "/manipulability_ellipsoid";
constexpr char kTypeTopic[] = "/singularity/type";
constexpr char kStatusTopic[] = "/singularity/status";
constexpr double kEllipsoidScale = 0.3;   // 타원체 반지름을 RViz 에서 몇 m 로 그릴지
constexpr double kQdotSmoothing = 0.3;    // 관절 속도 차분 추정의 지수 평활 계수
constexpr double kCsvFlushSec = 1.0;

std::string expand_user(const std::string & path)
{
  if (!path.empty() && path[0] == '~') {
    const char * home = std::getenv("HOME");
    if (home) {return std::string(home) + path.substr(1);}
  }
  return path;
}

std::string default_results_dir()
{
  const char * env = std::getenv("SINGULARITY_RESULTS_DIR");
  return expand_user(env && *env ? env : "~/singularity_results");
}

/// URDF 또는 xacro 파일 → URDF 글자열. xacro 는 xacro 명령으로 처리
std::string read_urdf(const std::string & path)
{
  const std::string suffix = ".xacro";
  if (path.size() >= suffix.size() && path.compare(path.size() - suffix.size(), suffix.size(), suffix) == 0) {
    std::string quoted = "'";
    for (char c : path) {quoted += c == '\'' ? std::string("'\\''") : std::string(1, c);}
    quoted += "'";
    std::unique_ptr<FILE, int (*)(FILE *)> pipe(popen(("xacro " + quoted).c_str(), "r"), pclose);
    if (pipe) {
      std::string out;
      std::array<char, 4096> buf{};
      std::size_t n;
      while ((n = std::fread(buf.data(), 1, buf.size(), pipe.get())) > 0) {out.append(buf.data(), n);}
      if (!out.empty()) {return out;}
    }
    // xacro 가 없거나 실패하면 그대로 읽어 봄 (m0609.urdf.xacro 는 매크로 없는 일반 URDF)
  }
  std::ifstream f(path);
  if (!f) {throw std::runtime_error("URDF 파일을 열지 못했습니다: " + path);}
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

std::string now_string(const char * fmt, bool millis = false)
{
  auto now = std::chrono::system_clock::now();
  std::time_t t = std::chrono::system_clock::to_time_t(now);
  std::tm tm{};
  localtime_r(&t, &tm);
  std::ostringstream os;
  os << std::put_time(&tm, fmt);
  if (millis) {
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000;
    os << '.' << std::setw(3) << std::setfill('0') << ms;
  }
  return os.str();
}

double unix_now()
{
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}
}  // namespace

class SingularityMonitor : public rclcpp::Node
{
public:
  SingularityMonitor()
  : Node("m0609_singularity_monitor")
  {
    std::string results_dir = expand_user(declare_parameter<std::string>("results_dir", default_results_dir()));
    fs::create_directories(results_dir);
    results_path_ = (fs::path(results_dir) / now_string("analysis_%Y%m%d_%H%M%S.csv")).string();

    joint_states_topic_ = declare_parameter<std::string>("joint_states_topic", "/joint_states");
    std::string description_topic = declare_parameter<std::string>("robot_description_topic", "/robot_description");
    std::string urdf_file = declare_parameter<std::string>("urdf_file", "");
    double rate = declare_parameter<double>("status_rate_hz", 15.0);
    status_period_ = rate <= 0 ? 0.0 : 1.0 / rate;
    warn_factor_ = declare_parameter<double>("warn_factor", singularity::kWarnFactor);

    if (!urdf_file.empty()) {
      std::string path = expand_user(urdf_file);
      if (!fs::is_regular_file(path)) {
        RCLCPP_ERROR(get_logger(), "URDF 파일이 없습니다: %s", path.c_str());
        throw std::runtime_error("URDF 파일이 없습니다: " + path);
      }
      RCLCPP_INFO(get_logger(), "URDF 파일에서 모델을 읽습니다: %s", path.c_str());
      setup(read_urdf(path));
    } else {
      // 노드가 늦게 켜져도 이전에 발행된 URDF 를 받도록 transient local
      RCLCPP_INFO(get_logger(), "URDF 데이터를 %s 토픽에서 기다리는 중...", description_topic.c_str());
      description_sub_ = create_subscription<std_msgs::msg::String>(
        description_topic, rclcpp::QoS(1).transient_local(),
        [this](std_msgs::msg::String::ConstSharedPtr msg) {
          if (kin_) {return;}   // 처음 한 번만
          RCLCPP_INFO(get_logger(), "URDF 데이터를 성공적으로 수신했습니다.");
          setup(msg->data);
        });
    }
  }

  ~SingularityMonitor() override
  {
    if (csv_.is_open()) {csv_.close();}
  }

private:
  /// URDF 로 모델을 만들고 발행·구독을 시작 (Python 판 __init__ 의 3번 이후)
  void setup(const std::string & urdf_xml)
  {
    try {
      kin_ = std::make_unique<singularity::Kinematics>(urdf_xml, singularity::kEndLink);
      RCLCPP_INFO(get_logger(), "로봇 모델 생성 성공 (팔 %zu축: %s → %s)", kin_->dof(), kin_->root_link().c_str(),
        singularity::kEndLink.c_str());
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "모델 로드 실패: %s", e.what());
      throw std::runtime_error(std::string("로봇 모델을 만들지 못했습니다: ") + e.what());
    }
    if (kin_->dof() != 6) {
      RCLCPP_WARN(get_logger(), "팔 모델의 관절 수가 6이 아닙니다 (DOF: %zu). 관절 이름을 확인하세요.", kin_->dof());
    }
    if (kin_->has_link(singularity::kWristLink)) {
      wrist_ = singularity::kWristLink;
    } else {
      RCLCPP_WARN(get_logger(), "'%s' 링크가 없어 특이점 종류 분류는 하지 않습니다.", singularity::kWristLink.c_str());
    }
    frame_id_ = kin_->root_link();   // RViz 마커 좌표계 (보통 base_link)

    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(kEllipsoidTopic, 10);
    manip_pub_ = create_publisher<std_msgs::msg::Float64>("/singularity/manipulability", 10);
    cond_pub_ = create_publisher<std_msgs::msg::Float64>("/singularity/condition_number", 10);
    sigma_pub_ = create_publisher<std_msgs::msg::Float64>("/singularity/sigma_min", 10);
    type_pub_ = create_publisher<std_msgs::msg::String>(kTypeTopic, 10);
    status_pub_ = create_publisher<std_msgs::msg::String>(kStatusTopic, 10);

    init_csv();
    RCLCPP_INFO(get_logger(), "기록 파일: %s", results_path_.c_str());
    flush_timer_ = create_wall_timer(std::chrono::duration<double>(kCsvFlushSec), [this] {csv_.flush();});

    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_states_topic_, 10, [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {joint_callback(*msg);});
    RCLCPP_INFO(get_logger(), "모니터링 시작! (DOF: %zu, 관절 토픽: %s, C++)", kin_->dof(), joint_states_topic_.c_str());
  }

  void init_csv()
  {
    csv_.open(results_path_);
    csv_ << "timestamp,q1,q2,q3,q4,q5,q6,manipulability,condition_number,singularity_type,sigma_min,"
            "wrist_idx,elbow_idx,shoulder_idx";
    for (int i = 0; i < 6; ++i) {
      for (int j = 0; j < 6; ++j) {csv_ << ",J_" << i << j;}
    }
    csv_ << "\r\n";   // Python csv 모듈과 같은 줄 끝
    csv_.flush();
  }

  void joint_callback(const sensor_msgs::msg::JointState & msg)
  {
    try {
      // 1. 관절 이름 → 값 (순서가 섞여 있거나 그리퍼 관절이 같이 와도 이름으로 찾음)
      std::unordered_map<std::string, double> pos;
      for (std::size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {pos[msg.name[i]] = msg.position[i];}
      const auto & names = kin_->joint_names();
      Eigen::VectorXd q(names.size());
      std::size_t found = 0;
      for (std::size_t i = 0; i < names.size(); ++i) {
        auto it = pos.find(names[i]);
        if (it != pos.end()) {q(found++) = it->second;}
      }
      if (found != names.size()) {
        if (!missing_warned_) {
          missing_warned_ = true;
          std::string got, want;
          for (const auto & n : msg.name) {got += n + " ";}
          for (const auto & n : names) {want += n + " ";}
          RCLCPP_WARN(get_logger(), "/joint_states 에서 관절 %zu개를 찾지 못해 분석을 건너뜁니다. 받은 이름: %s/ 기대한 이름: %s",
            names.size(), got.c_str(), want.c_str());
        }
        return;
      }

      auto qdot = joint_velocity(msg, q);
      singularity::Analysis a = singularity::analyze(*kin_, q, singularity::kEndLink, wrist_);
      std::string kind = singularity::label(a.types);

      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "Manipulability: %.4f | Condition: %.2f | %s",
        a.manipulability, a.condition_number, kind.c_str());
      if (kind != last_type_) {
        if (kind == "normal") {
          RCLCPP_INFO(get_logger(), "특이점 영역을 벗어났습니다.");
        } else {
          RCLCPP_WARN(get_logger(), "특이점 근처 진입: %s (지표: %s)", kind.c_str(), fmt_indices(a).c_str());
        }
        last_type_ = kind;
      }

      save_to_csv(q, a, kind);
      publish_metrics(a, kind);
      publish_ellipsoids(q, a);
      publish_status(q, qdot, a);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "데이터 처리 중 오류 발생: %s", e.what());
    }
  }

  /// 관절 속도(rad/s): /joint_states 에 velocity 가 있으면 그대로, 없으면 차분을 지수 평활. 아직 모르면 없음
  std::optional<Eigen::VectorXd> joint_velocity(const sensor_msgs::msg::JointState & msg, const Eigen::VectorXd & q)
  {
    const auto & names = kin_->joint_names();
    if (!msg.velocity.empty() && msg.velocity.size() == msg.name.size()) {
      std::unordered_map<std::string, double> vel;
      for (std::size_t i = 0; i < msg.name.size(); ++i) {vel[msg.name[i]] = msg.velocity[i];}
      Eigen::VectorXd v(names.size());
      bool all = true;
      for (std::size_t i = 0; i < names.size() && all; ++i) {
        auto it = vel.find(names[i]);
        if (it == vel.end()) {all = false;} else {v(i) = it->second;}
      }
      if (all) {
        qdot_ = v;
        return qdot_;
      }
    }
    auto now = std::chrono::steady_clock::now();
    if (prev_q_) {
      double dt = std::chrono::duration<double>(now - prev_t_).count();
      if (dt > 0.5) {                 // 오래 끊겼다가 다시 들어오면 처음부터
        qdot_.reset();
      } else if (dt > 1e-4) {
        Eigen::VectorXd raw = (q - *prev_q_) / dt;
        qdot_ = qdot_ ? Eigen::VectorXd(kQdotSmoothing * raw + (1 - kQdotSmoothing) * *qdot_) : raw;
      }
    }
    prev_q_ = q;
    prev_t_ = now;
    return qdot_;
  }

  void publish_status(const Eigen::VectorXd & q, const std::optional<Eigen::VectorXd> & qdot,
    const singularity::Analysis & a)
  {
    auto now = std::chrono::steady_clock::now();
    if (last_status_ && std::chrono::duration<double>(now - *last_status_).count() < status_period_) {return;}
    last_status_ = now;
    std::optional<singularity::Gradient> grad;
    if (wrist_) {
      grad = singularity::index_gradient(*kin_, q, singularity::kEndLink, *wrist_, 1e-5, a.indices);
    }
    Json geometry = singularity::arm_geometry(*kin_, q, a.J);
    Json status = singularity::build_status(a, q, qdot, grad, unix_now(), warn_factor_, geometry);
    std_msgs::msg::String msg;
    msg.data = status.dump();
    status_pub_->publish(msg);
  }

  static std::string fmt_indices(const singularity::Analysis & a)
  {
    if (!a.indices) {return "n/a";}
    char buf[128];
    std::snprintf(buf, sizeof(buf), "wrist=%.3f, elbow=%.3f, shoulder=%.3f", (*a.indices)[0], (*a.indices)[1],
      (*a.indices)[2]);
    return buf;
  }

  void save_to_csv(const Eigen::VectorXd & q, const singularity::Analysis & a, const std::string & kind)
  {
    using singularity::format_number;
    csv_ << now_string("%H:%M:%S", true);
    for (int i = 0; i < 6; ++i) {csv_ << ',' << format_number(q(i));}
    csv_ << ',' << format_number(a.manipulability) << ',' << format_number(a.condition_number) << ',' << kind << ','
         << format_number(a.sigma_min);
    for (int k = 0; k < singularity::kNumKinds; ++k) {
      csv_ << ',';
      if (a.indices) {csv_ << format_number((*a.indices)[k]);}
    }
    for (int i = 0; i < 6; ++i) {
      for (int j = 0; j < 6; ++j) {csv_ << ',' << format_number(a.J(i, j));}
    }
    csv_ << "\r\n";   // 디스크에는 flush 타이머가 1초마다 내보냄
  }

  void publish_metrics(const singularity::Analysis & a, const std::string & kind)
  {
    std_msgs::msg::Float64 m;
    m.data = a.manipulability;
    manip_pub_->publish(m);
    m.data = a.condition_number;
    cond_pub_->publish(m);
    m.data = a.sigma_min;
    sigma_pub_->publish(m);
    std_msgs::msg::String t;
    t.data = kind;
    type_pub_->publish(t);
  }

  /// RViz 가동성 타원체: 손목 중심에 팔(arm)·손목(wrist) 두 개. 손목 링크가 없으면 말단 선속도 하나
  void publish_ellipsoids(const Eigen::VectorXd & q, const singularity::Analysis & a)
  {
    struct Item { std::string ns; singularity::Ellipsoid e; bool singular; };
    std::vector<Item> items;
    Eigen::Vector3d center;
    auto has = [&](const char * t) {return std::find(a.types.begin(), a.types.end(), t) != a.types.end();};
    if (wrist_ && a.ellipsoid_arm && a.ellipsoid_wrist) {
      center = kin_->position(q, *wrist_);
      items.push_back({"arm", *a.ellipsoid_arm, has("elbow") || has("shoulder")});
      items.push_back({"wrist", *a.ellipsoid_wrist, has("wrist")});
    } else {
      center = kin_->position(q, singularity::kEndLink);
      items.push_back({"linear", a.ellipsoid_linear, false});
    }

    visualization_msgs::msg::MarkerArray arr;
    auto stamp = now();
    for (std::size_t i = 0; i < items.size(); ++i) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = frame_id_;
      m.header.stamp = stamp;
      m.ns = items[i].ns;
      m.id = static_cast<int>(i);
      m.type = visualization_msgs::msg::Marker::SPHERE;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.position.x = center.x();
      m.pose.position.y = center.y();
      m.pose.position.z = center.z();
      auto quat = singularity::rotation_to_quaternion(items[i].e.axes);   // 타원체 축 방향 = U 의 열
      m.pose.orientation.x = quat[0];
      m.pose.orientation.y = quat[1];
      m.pose.orientation.z = quat[2];
      m.pose.orientation.w = quat[3];
      // SPHERE 의 scale 은 지름. 너무 얇으면 안 보이므로 최소 5 mm
      m.scale.x = std::max(2 * items[i].e.radii(0) * kEllipsoidScale, 0.005);
      m.scale.y = std::max(2 * items[i].e.radii(1) * kEllipsoidScale, 0.005);
      m.scale.z = std::max(2 * items[i].e.radii(2) * kEllipsoidScale, 0.005);
      if (items[i].singular) {
        m.color.r = 0.9f; m.color.g = 0.2f; m.color.b = 0.2f;
      } else {
        m.color.r = 0.2f; m.color.g = 0.8f; m.color.b = 0.3f;
      }
      m.color.a = 0.45f;
      arr.markers.push_back(m);
    }
    marker_pub_->publish(arr);
  }

  std::unique_ptr<singularity::Kinematics> kin_;
  std::optional<std::string> wrist_;
  std::string frame_id_ = "base_link";
  std::string joint_states_topic_;
  std::string results_path_;
  std::ofstream csv_;
  double status_period_ = 0.0;
  double warn_factor_ = singularity::kWarnFactor;
  bool missing_warned_ = false;
  std::string last_type_ = "normal";
  std::optional<std::chrono::steady_clock::time_point> last_status_;
  std::optional<Eigen::VectorXd> prev_q_, qdot_;
  std::chrono::steady_clock::time_point prev_t_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr manip_pub_, cond_pub_, sigma_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr type_pub_, status_pub_;
  rclcpp::TimerBase::SharedPtr flush_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<SingularityMonitor>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("m0609_singularity_monitor"), "%s", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
