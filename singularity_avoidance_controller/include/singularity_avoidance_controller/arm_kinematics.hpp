// URDF → 실시간 루프용 기구학 (KDL). 풀이기·배열을 만들 때 한 번만 잡아 두고 주기마다 새로 만들지 않는다.
// singularity_analysis_cpp 의 Kinematics 와 같은 사슬·같은 Jacobian (base 좌표계, 기준점 = 링크 원점,
// 위 3행 선속도 / 아래 3행 각속도) 이지만, 그쪽은 부를 때마다 풀이기를 만들어서 1kHz 제어 루프에는 맞지 않아 따로 둔다.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <kdl/chain.hpp>
#include <kdl/frames.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/jntarray.hpp>

#include "singularity_avoidance_controller/avoidance.hpp"

namespace KDL
{
class ChainJntToJacSolver;
class ChainFkSolverPos_recursive;
}

namespace singularity_avoidance
{

class ArmKinematics
{
public:
  /// URDF 글자열. 루트 → end_link 가 회전 관절 6개, 루트 → wrist_link 가 앞쪽 관절(3개 이상)이어야 함.
  /// 아니면 std::runtime_error
  ArmKinematics(const std::string & urdf_xml, const std::string & end_link = "link_6",
    const std::string & wrist_link = "link_5");
  ~ArmKinematics();
  ArmKinematics(const ArmKinematics &) = delete;
  ArmKinematics & operator=(const ArmKinematics &) = delete;

  /// 루트 쪽부터의 관절 이름 6개
  const std::vector<std::string> & joint_names() const {return joint_names_;}
  const std::string & root_link() const {return root_;}

  /// 말단 6x6 Jacobian 과 손목 중심 Jacobian 의 선속도 앞 3열 (3x3)
  void jacobians(const Vector6d & q, Matrix6d & J_end, Eigen::Matrix3d & J_wrist_linear);
  /// 세 지표만
  Indices indices(const Vector6d & q);
  /// 지표 기울기 ∂s/∂q (전진 차분, Jacobian 2개 × 6번). base 는 q 에서의 지표
  void gradients(const Vector6d & q, const Indices & base, Gradients & out, double eps = 1e-5);
  /// 말단(end_link 원점) 자세 (루트 좌표계)
  Eigen::Isometry3d forward(const Vector6d & q);

private:
  std::string root_;
  std::vector<std::string> joint_names_;
  KDL::Chain end_chain_, wrist_chain_;
  std::unique_ptr<KDL::ChainJntToJacSolver> end_jac_, wrist_jac_;
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> end_fk_;
  KDL::JntArray q_end_, q_wrist_;
  KDL::Jacobian jac_end_, jac_wrist_;
  KDL::Frame frame_;
};

}  // namespace singularity_avoidance
