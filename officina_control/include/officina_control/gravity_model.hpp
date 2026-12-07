// Modello di gravita' dell'iiwa con KDL (Step 4a.6).
//
// Costruisce la catena base_link -> tip_link dall'URDF (lo stesso di Gazebo, letto da
// /robot_description) e calcola g(q) con KDL::ChainDynParam. Il carico agganciato
// (lamiera) si aggiunge come segmento fisso dopo il tip, con massa e baricentro noti.
// Stessa logica di KDLRobot::update()/getGravity() dell'homework ros2_kdl, ma con la
// catena scelta per nome (world -> tool0) invece che "penultimo segmento".
#pragma once

#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>

#include <Eigen/Dense>
#include <memory>
#include <string>
#include <vector>

namespace officina_control
{

struct JointInfo
{
  std::string name;
  double lower{0.0}, upper{0.0};   // [rad] dall'URDF
  double effort{0.0};              // [Nm] coppia massima dall'URDF
};

class GravityModel
{
public:
  // false + messaggio in err se l'URDF non si legge o la catena non esiste.
  bool init(const std::string & urdf_xml, const std::string & base_link,
            const std::string & tip_link, std::string & err);

  std::size_t size() const {return joints_.size();}
  const std::vector<JointInfo> & joints() const {return joints_;}

  // Carico rigidamente agganciato al tip: massa [kg], baricentro nel frame del tip [m],
  // momenti d'inerzia principali nel baricentro [kg m^2] (assi di tool0; non entrano in g(q),
  // servono solo a B(q)). mass <= 0 toglie il carico.
  void setPayload(double mass, const Eigen::Vector3d & com_in_tip,
                  const Eigen::Vector3d & inertia_diag = Eigen::Vector3d::Zero());
  double payloadMass() const {return payload_mass_;}

  // g(q) [Nm], q nell'ordine dei giunti della catena (joints()).
  Eigen::VectorXd gravity(const Eigen::VectorXd & q);

  // dg/dq per differenze finite centrali (serve per alfa = max ||dg/dq||).
  Eigen::MatrixXd gravityJacobian(const Eigen::VectorXd & q, double h = 1e-6);

  // B(q): matrice d'inerzia nello spazio dei giunti [kg m^2] (4a.6.2: B_ii = inerzia vista dal
  // giunto i, per scegliere e verificare Kp e Kd).
  Eigen::MatrixXd massMatrix(const Eigen::VectorXd & q);

private:
  void rebuildSolver();

  KDL::Chain arm_;                 // catena del robot
  KDL::Chain chain_;               // arm_ + eventuale carico: ChainDynParam ne tiene un RIFERIMENTO
  std::unique_ptr<KDL::ChainDynParam> dyn_;
  std::vector<JointInfo> joints_;
  double payload_mass_{0.0};
  Eigen::Vector3d payload_com_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d payload_inertia_{Eigen::Vector3d::Zero()};
};

}  // namespace officina_control
