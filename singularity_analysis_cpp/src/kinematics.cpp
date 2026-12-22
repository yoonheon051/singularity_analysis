#include "singularity_analysis_cpp/kinematics.hpp"

#include <algorithm>
#include <stdexcept>

#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>

namespace singularity
{

namespace
{
KDL::JntArray to_kdl(const Eigen::VectorXd & q, unsigned int n)
{
  if (static_cast<unsigned int>(q.size()) < n) {
    throw std::invalid_argument("관절각 개수가 모자람");
  }
  KDL::JntArray a(n);
  for (unsigned int i = 0; i < n; ++i) {a(i) = q(i);}
  return a;
}
}  // namespace

Kinematics::Kinematics(const std::string & urdf_xml, const std::string & end_link)
: end_(end_link)
{
  KDL::Tree tree;
  if (!kdl_parser::treeFromString(urdf_xml, tree)) {
    throw std::runtime_error("URDF 를 KDL 트리로 읽지 못했습니다");
  }
  root_ = tree.getRootSegment()->first;
  for (const auto & seg : tree.getSegments()) {links_.push_back(seg.first);}
  if (!has_link(end_link)) {
    throw std::runtime_error("URDF 에 '" + end_link + "' 링크가 없습니다");
  }

  // 루트 → end_link 사슬. 이 사슬 위의 링크마다 (루트 → 그 링크) 사슬을 따로 만들어 둔다
  auto end_chain = std::make_unique<KDL::Chain>();
  if (!tree.getChain(root_, end_link, *end_chain)) {
    throw std::runtime_error("'" + root_ + "' → '" + end_link + "' 사슬을 만들지 못했습니다");
  }
  unsigned int joints_so_far = 0;
  for (unsigned int i = 0; i < end_chain->getNrOfSegments(); ++i) {
    const auto & seg = end_chain->getSegment(i);
    auto c = std::make_unique<KDL::Chain>();
    tree.getChain(root_, seg.getName(), *c);
    // 관절 수가 늘었으면 이 구간의 관절은 움직이는 관절 (고정 관절 종류 이름은 KDL 버전마다 달라서 이렇게 셈)
    if (c->getNrOfJoints() > joints_so_far) {
      joint_names_.push_back(seg.getJoint().getName());
      joints_so_far = c->getNrOfJoints();
    }
    chains_[seg.getName()] = std::move(c);
  }
  chains_[end_link] = std::move(end_chain);
}

Kinematics::~Kinematics() = default;
Kinematics::Kinematics(Kinematics &&) noexcept = default;
Kinematics & Kinematics::operator=(Kinematics &&) noexcept = default;

bool Kinematics::has_link(const std::string & link) const
{
  return std::find(links_.begin(), links_.end(), link) != links_.end();
}

const KDL::Chain & Kinematics::chain(const std::string & link) const
{
  auto it = chains_.find(link);
  if (it == chains_.end()) {
    throw std::invalid_argument("'" + link + "' 는 '" + root_ + "' → '" + end_ + "' 사슬 위의 링크가 아닙니다");
  }
  return *it->second;
}

Eigen::MatrixXd Kinematics::jacobian(const Eigen::VectorXd & q, const std::string & link) const
{
  const KDL::Chain & c = chain(link);
  unsigned int n = c.getNrOfJoints();
  KDL::Jacobian J(n);
  KDL::ChainJntToJacSolver solver(c);
  if (n > 0 && solver.JntToJac(to_kdl(q, n), J) < 0) {
    throw std::runtime_error("Jacobian 계산 실패");
  }
  // KDL 은 기준점이 사슬 끝(링크 원점), 기준 좌표계가 base — Toolbox jacob0 과 같다
  Eigen::MatrixXd out(6, n);
  for (unsigned int col = 0; col < n; ++col) {
    for (unsigned int row = 0; row < 6; ++row) {out(row, col) = J(row, col);}
  }
  return out;
}

Eigen::Vector3d Kinematics::position(const Eigen::VectorXd & q, const std::string & link) const
{
  const KDL::Chain & c = chain(link);
  KDL::ChainFkSolverPos_recursive fk(c);
  KDL::Frame f;
  if (fk.JntToCart(to_kdl(q, c.getNrOfJoints()), f) < 0) {
    throw std::runtime_error("순기구학 계산 실패");
  }
  return {f.p.x(), f.p.y(), f.p.z()};
}

}  // namespace singularity
