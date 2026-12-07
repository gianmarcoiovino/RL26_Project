#include "officina_control/gravity_model.hpp"

#include <kdl/jntarray.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf/model.h>

namespace officina_control
{

bool GravityModel::init(const std::string & urdf_xml, const std::string & base_link,
                        const std::string & tip_link, std::string & err)
{
  urdf::Model model;
  if (!model.initString(urdf_xml)) {
    err = "URDF non valido";
    return false;
  }
  KDL::Tree tree;
  if (!kdl_parser::treeFromUrdfModel(model, tree)) {
    err = "kdl_parser: albero KDL non costruito";
    return false;
  }
  if (!tree.getChain(base_link, tip_link, arm_)) {
    err = "catena " + base_link + " -> " + tip_link + " non trovata";
    return false;
  }

  // Giunti mobili della catena, in ordine base -> tip, con limiti e coppia massima dall'URDF.
  joints_.clear();
  for (const auto & seg : arm_.segments) {
    const auto & kj = seg.getJoint();
    if (kj.getType() == KDL::Joint::Fixed) {continue;}
    JointInfo ji;
    ji.name = kj.getName();
    const auto uj = model.getJoint(ji.name);
    if (uj && uj->limits) {
      ji.lower = uj->limits->lower;
      ji.upper = uj->limits->upper;
      ji.effort = uj->limits->effort;
    }
    joints_.push_back(ji);
  }
  rebuildSolver();
  return true;
}

void GravityModel::setPayload(double mass, const Eigen::Vector3d & com_in_tip,
                              const Eigen::Vector3d & inertia_diag)
{
  payload_mass_ = mass > 0.0 ? mass : 0.0;
  payload_com_ = com_in_tip;
  payload_inertia_ = inertia_diag;
  rebuildSolver();
}

void GravityModel::rebuildSolver()
{
  chain_ = arm_;
  if (payload_mass_ > 0.0) {
    // Segmento fisso dopo il tip: il suo frame coincide con il tip (tool0), quindi il
    // baricentro e' espresso in tool0. L'inerzia rotazionale (nel baricentro) non entra in
    // g(q): il PD la lascia a zero, gravity_check la usa per B(q) con la lamiera (4a.6.2).
    chain_.addSegment(KDL::Segment(
        "payload", KDL::Joint("payload_fixed", KDL::Joint::Fixed), KDL::Frame::Identity(),
        KDL::RigidBodyInertia(payload_mass_,
                              KDL::Vector(payload_com_.x(), payload_com_.y(), payload_com_.z()),
                              KDL::RotationalInertia(payload_inertia_.x(), payload_inertia_.y(),
                                                     payload_inertia_.z()))));
  }
  dyn_ = std::make_unique<KDL::ChainDynParam>(chain_, KDL::Vector(0.0, 0.0, -9.8));
}

Eigen::VectorXd GravityModel::gravity(const Eigen::VectorXd & q)
{
  KDL::JntArray kq(size()), g(size());
  kq.data = q;
  dyn_->JntToGravity(kq, g);
  return g.data;
}

Eigen::MatrixXd GravityModel::gravityJacobian(const Eigen::VectorXd & q, double h)
{
  const auto n = static_cast<Eigen::Index>(size());
  Eigen::MatrixXd J(n, n);
  for (Eigen::Index j = 0; j < n; ++j) {
    Eigen::VectorXd qp = q, qm = q;
    qp(j) += h;
    qm(j) -= h;
    J.col(j) = (gravity(qp) - gravity(qm)) / (2.0 * h);
  }
  return J;
}

Eigen::MatrixXd GravityModel::massMatrix(const Eigen::VectorXd & q)
{
  KDL::JntArray kq(size());
  KDL::JntSpaceInertiaMatrix B(size());
  kq.data = q;
  dyn_->JntToMass(kq, B);
  return B.data;
}

}  // namespace officina_control
