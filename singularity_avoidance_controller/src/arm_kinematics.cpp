#include "singularity_avoidance_controller/arm_kinematics.hpp"

#include <stdexcept>

#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>

namespace singularity_avoidance
{

ArmKinematics::ArmKinematics(const std::string & urdf_xml, const std::string & end_link, const std::string & wrist_link)
{
  KDL::Tree tree;
  if (!kdl_parser::treeFromString(urdf_xml, tree)) {
    throw std::runtime_error("URDF 를 KDL 트리로 읽지 못했습니다");
  }
  root_ = tree.getRootSegment()->first;
  if (!tree.getChain(root_, end_link, end_chain_)) {
    throw std::runtime_error("'" + root_ + "' → '" + end_link + "' 사슬을 만들지 못했습니다");
  }
  if (!tree.getChain(root_, wrist_link, wrist_chain_)) {
    throw std::runtime_error("'" + root_ + "' → '" + wrist_link + "' 사슬을 만들지 못했습니다");
  }
  if (end_chain_.getNrOfJoints() != 6) {
    throw std::runtime_error("'" + end_link + "' 까지 움직이는 관절이 6개가 아닙니다 (" +
            std::to_string(end_chain_.getNrOfJoints()) + "개)");
  }
  if (wrist_chain_.getNrOfJoints() < 3 || wrist_chain_.getNrOfJoints() > 6) {
    throw std::runtime_error("'" + wrist_link + "' 까지 움직이는 관절이 3~6개가 아닙니다");
  }

  // 움직이는 관절 이름 (고정 관절 종류 이름이 KDL 버전마다 달라서, 사슬을 늘려 가며 관절 수가 느는 구간으로 셈)
  unsigned int so_far = 0;
  for (unsigned int i = 0; i < end_chain_.getNrOfSegments(); ++i) {
    const auto & seg = end_chain_.getSegment(i);
    KDL::Chain c;
    tree.getChain(root_, seg.getName(), c);
    if (c.getNrOfJoints() > so_far) {
      joint_names_.push_back(seg.getJoint().getName());
      so_far = c.getNrOfJoints();
    }
  }

  end_jac_ = std::make_unique<KDL::ChainJntToJacSolver>(end_chain_);
  wrist_jac_ = std::make_unique<KDL::ChainJntToJacSolver>(wrist_chain_);
  end_fk_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(end_chain_);
  q_end_.resize(end_chain_.getNrOfJoints());
  q_wrist_.resize(wrist_chain_.getNrOfJoints());
  jac_end_.resize(end_chain_.getNrOfJoints());
  jac_wrist_.resize(wrist_chain_.getNrOfJoints());
}

ArmKinematics::~ArmKinematics() = default;

void ArmKinematics::jacobians(const Vector6d & q, Matrix6d & J_end, Eigen::Matrix3d & J_wrist_linear)
{
  for (unsigned int i = 0; i < q_end_.rows(); ++i) {q_end_(i) = q(i);}
  for (unsigned int i = 0; i < q_wrist_.rows(); ++i) {q_wrist_(i) = q(i);}
  if (end_jac_->JntToJac(q_end_, jac_end_) < 0 || wrist_jac_->JntToJac(q_wrist_, jac_wrist_) < 0) {
    // 크기가 맞으면 실패하지 않음. 혹시 실패하면 특이점으로 보이게 0 을 줌 (컨트롤러는 그 방향 속도를 버림)
    J_end.setZero();
    J_wrist_linear.setZero();
    return;
  }
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {J_end(r, c) = jac_end_(r, c);}
  }
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {J_wrist_linear(r, c) = jac_wrist_(r, c);}
  }
}

Indices ArmKinematics::indices(const Vector6d & q)
{
  Matrix6d J;
  Eigen::Matrix3d Jw;
  jacobians(q, J, Jw);
  return singularity_indices(J, Jw);
}

void ArmKinematics::gradients(const Vector6d & q, const Indices & base, Gradients & out, double eps)
{
  for (int j = 0; j < 6; ++j) {
    Vector6d qp = q;
    qp(j) += eps;
    const Indices s = indices(qp);
    for (int k = 0; k < kNumKinds; ++k) {out[k](j) = (s[k] - base[k]) / eps;}
  }
}

Eigen::Isometry3d ArmKinematics::forward(const Vector6d & q)
{
  for (unsigned int i = 0; i < q_end_.rows(); ++i) {q_end_(i) = q(i);}
  end_fk_->JntToCart(q_end_, frame_);
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {T.linear()(r, c) = frame_.M(r, c);}
    T.translation()(r) = frame_.p(r);
  }
  return T;
}

}  // namespace singularity_avoidance
