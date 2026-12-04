// Movimenti del braccio con Pilz Industrial Motion Planner (Step 4a.5b).
//
//  - ptp(): trasferimento nello spazio dei GIUNTI verso una configurazione nota
//           (Pilz PTP: tutti i giunti partono e arrivano insieme, sempre lo stesso moto);
//  - lin(): retta del TCP verso una posa ASSOLUTA in world (Pilz LIN, profilo trapezoidale);
//  - ikFromSeed(): configurazione di giunto per una posa, calcolata SEMPRE dallo stesso seme
//           (es. home) e accettata solo lontano dai finecorsa -> deterministica, ripetibile.
// Pianificazione ed esecuzione sono quelle standard di MoveIt (plan() + execute()):
// la traiettoria arriva gia' temporizzata da Pilz. Dopo ogni moto si misura l'errore
// finale rispetto al nominale (a robot fermo) e si scrive una riga di CSV.
#pragma once

#include <functional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <rclcpp/rclcpp.hpp>

namespace officina_manipulation
{

struct MotionOptions
{
  std::string pilz_pipeline = "pilz";          // nome in planning_pipelines_config.yaml
  // Trasferimenti: "pilz" (PTP, ripetibile) oppure "ompl" (RRTConnect, aggira gli ostacoli)
  std::string transfer_pipeline = "pilz";
  double ptp_velocity_scaling = 0.2;
  double ptp_acceleration_scaling = 0.2;
  double lin_velocity_scaling = 0.1;
  double lin_acceleration_scaling = 0.1;
  double settle_time = 0.3;                    // [s sim] attesa prima di pianificare e misurare
  double joint_limit_margin = 0.35;            // [rad] distanza minima dai finecorsa (IK)
  std::string csv_path;                        // vuoto = niente CSV
  std::string run_id;
  std::string interface = "position";
};

struct MotionResult
{
  bool ok = false;
  std::string message;
  int attempts = 0;
  double pos_err_mm = 0.0;      // LIN: |posizione finale - goal|
  double rot_err_deg = 0.0;     // LIN: angolo tra orientamento finale e goal
  double joint_err_deg = 0.0;   // PTP: max |giunto finale - target|
  double plan_s = 0.0;          // tempo reale di pianificazione
  double exec_s = 0.0;          // tempo simulato di esecuzione
};

class ArmMotion
{
public:
  ArmMotion(moveit::planning_interface::MoveGroupInterface & mgi,
    const rclcpp::Node::SharedPtr & node, const MotionOptions & opt);

  // Valori di giunto di una posa con nome dell'SRDF (ordine delle variabili del gruppo).
  std::vector<double> namedJoints(const std::string & name);

  // IK della posa di 'eef' partendo da 'seed'; lancia std::runtime_error se non trova una
  // soluzione con tutti i giunti ad almeno joint_limit_margin dai finecorsa.
  std::vector<double> ikFromSeed(const geometry_msgs::msg::Pose & pose, const std::string & eef,
    const std::vector<double> & seed) const;

  MotionResult ptp(const std::vector<double> & joints, const std::string & label);
  MotionResult ptpNamed(const std::string & name, const std::string & label);
  MotionResult lin(const std::string & eef, const geometry_msgs::msg::Pose & goal,
    const std::string & label);

  void sleepSim(double sec) const;

private:
  MotionResult run(const std::string & label, const std::string & type,
    const std::function<void()> & set_target);
  void writeCsv(const std::string & label, const std::string & type, const MotionResult & r) const;

  moveit::planning_interface::MoveGroupInterface & mgi_;
  rclcpp::Node::SharedPtr node_;
  MotionOptions opt_;
};

}  // namespace officina_manipulation
