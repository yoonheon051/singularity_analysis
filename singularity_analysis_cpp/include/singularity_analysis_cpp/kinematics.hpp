// URDF → 기구학 모델 (KDL). Python 판에서 Robotics Toolbox 가 하던 jacob0 / fkine 자리.
// - 루트 링크(보통 base_link)부터 각 링크까지 사슬을 KDL 로 만들어 둔다. 그리퍼·곁가지 링크는 사슬에 들어가지 않으므로
//   Python 판의 arm_only_urdf() 처럼 항상 팔 6축만 계산한다.
// - Jacobian 은 base 좌표계, 기준점은 그 링크 원점 (Toolbox jacob0 과 같음). 위 3행 = 선속도, 아래 3행 = 각속도
#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>

namespace KDL
{
class Chain;
}

namespace singularity
{

class Kinematics
{
public:
  /// URDF 글자열로 만든다. URDF 를 못 읽거나 end_link 가 없으면 std::runtime_error
  explicit Kinematics(const std::string & urdf_xml, const std::string & end_link = "link_6");
  ~Kinematics();
  Kinematics(Kinematics &&) noexcept;
  Kinematics & operator=(Kinematics &&) noexcept;

  /// 루트 → end_link 사슬의 회전 관절 이름 (루트 쪽부터). /joint_states 에서 이 이름으로 값을 찾는다
  const std::vector<std::string> & joint_names() const { return joint_names_; }
  std::size_t dof() const { return joint_names_.size(); }
  const std::string & root_link() const { return root_; }
  const std::string & end_link() const { return end_; }
  bool has_link(const std::string & link) const;

  /// 6 x (link 까지의 관절 수) Jacobian. q 는 joint_names() 순서의 관절각 (앞쪽만 씀)
  Eigen::MatrixXd jacobian(const Eigen::VectorXd & q, const std::string & link) const;
  /// link 원점의 위치 (base 좌표계, m)
  Eigen::Vector3d position(const Eigen::VectorXd & q, const std::string & link) const;

private:
  const KDL::Chain & chain(const std::string & link) const;

  std::string root_, end_;
  std::vector<std::string> joint_names_;
  std::vector<std::string> links_;                              // URDF 의 모든 링크 이름
  std::map<std::string, std::unique_ptr<KDL::Chain>> chains_;   // 링크별 루트 → 링크 사슬 (end_link 까지의 링크들)
};

}  // namespace singularity
