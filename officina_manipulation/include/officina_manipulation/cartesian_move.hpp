// Movimento lineare cartesiano del TCP (Step 4a.5), riusato dalle action dello Step 5.
//
// linearMoveTo():
//   1. retta A -> B con A = posa attuale (misurata) dell'end effector, B = goal ASSOLUTO in world
//      (posizione + orientamento): un residuo del tratto precedente viene corretto, non trascinato;
//   2. computeCartesianPath (eef_step, jump_threshold): accettata solo se fraction == 1.0;
//   3. ri-temporizzazione lato client con TOTG (Time-Optimal Trajectory Generation) e scaling
//      propri dei tratti cartesiani (indipendente da cosa fa il servizio di move_group);
//   4. esecuzione; intanto un thread campiona la posa dell'end effector (/joint_states + URDF)
//      e calcola lo scostamento dalla retta A-B.
#pragma once

#include <string>

#include <Eigen/Geometry>
#include <moveit/move_group_interface/move_group_interface.h>
#include <rclcpp/rclcpp.hpp>

namespace officina_manipulation
{

struct LineMoveOptions
{
  double eef_step = 0.005;           // [m] passo di interpolazione della retta
  double jump_threshold = 0.0;       // 0 = controllo dei salti di giunto disattivato
  bool avoid_collisions = true;
  double velocity_scaling = 0.05;    // frazione dei limiti di giunto (TOTG)
  double acceleration_scaling = 0.05;
  double sample_period = 0.02;       // [s, tempo reale] campionamento del TCP
};

struct LineMoveResult
{
  bool ok = false;
  std::string message;
  double fraction = 0.0;
  size_t n_waypoints = 0;   // punti della traiettoria di giunto
  size_t n_samples = 0;     // campioni del TCP durante l'esecuzione
  double length_mm = 0.0;
  double max_dev_mm = 0.0;  // max distanza del TCP dalla retta A-B
  double rms_dev_mm = 0.0;
  double end_err_mm = 0.0;  // |TCP finale - B|: errore rispetto al punto NOMINALE
  double max_rot_deg = 0.0; // max scostamento d'orientamento rispetto a quello del goal
  double duration_s = 0.0;  // tempo simulato (clock del nodo)
};

LineMoveResult linearMoveTo(
  moveit::planning_interface::MoveGroupInterface & mgi, const rclcpp::Node::SharedPtr & node,
  const std::string & eef, const geometry_msgs::msg::Pose & goal, const LineMoveOptions & opt);

// Aggiunge una riga al CSV (crea cartella e intestazione se mancano). "~" = $HOME.
void appendCsv(const std::string & path, const std::string & run_id, const std::string & interface,
  const std::string & label, const std::string & eef, const LineMoveResult & r);

}  // namespace officina_manipulation
