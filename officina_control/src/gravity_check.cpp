// gravity_check (Step 4a.6.1): numeri del modello di gravita' per scegliere e giustificare Kp.
//
// Con la scena avviata (position o effort), legge /robot_description e /joint_states e stampa:
//   1. g(q) nella configurazione attuale e nelle configurazioni di prova (yaml),
//      senza e con la lamiera agganciata;
//   2. alfa = max ||dg/dq||_2 (norma spettrale, differenze finite) su n_samples configurazioni
//      casuali entro i limiti URDF e sulle configurazioni di prova, senza e con lamiera.
// Condizione sufficiente di stabilita' del PD con compensazione di gravita' g(q_d):
//   lambda_min(Kp) > alfa   (Kp diagonale: min_i Kp_i > alfa).
//
//   ros2 run officina_control gravity_check --ros-args --params-file 
//     $(ros2 pkg prefix officina_control)/share/officina_control/config/gravity_check.yaml     
//unica riga di terminakle obv
#include <algorithm>
#include <chrono>
#include <iostream>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>

#include "officina_control/gravity_model.hpp"

namespace
{
std::string fmt(const Eigen::VectorXd & v, int prec = 2)
{
  std::ostringstream s;
  s.setf(std::ios::fixed);
  s.precision(prec);
  s << '[';
  for (Eigen::Index i = 0; i < v.size(); ++i) {s << (i ? ", " : "") << v(i);}
  s << ']';
  return s.str();
}

double spectralNorm(const Eigen::MatrixXd & A)
{
  return Eigen::JacobiSVD<Eigen::MatrixXd>(A).singularValues()(0);
}

// Primo messaggio di un topic, con QoS scelta (/robot_description e' transient_local).
template<class MsgT>
bool waitFor(const rclcpp::Node::SharedPtr & node, const std::string & topic,
             const rclcpp::QoS & qos, double timeout_s, MsgT & out)
{
  bool got = false;
  auto sub = node->create_subscription<MsgT>(
      topic, qos, [&](typename MsgT::ConstSharedPtr m) {out = *m; got = true;});
  const auto t0 = std::chrono::steady_clock::now();
  while (rclcpp::ok() && !got &&
         std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < timeout_s)
  {
    rclcpp::spin_some(node);
    rclcpp::sleep_for(std::chrono::milliseconds(10));
  }
  return got;
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("gravity_check");
  const auto base = node->declare_parameter("base_link", std::string("world"));
  const auto tip = node->declare_parameter("tip_link", std::string("tool0"));
  const auto names = node->declare_parameter("test_names", std::vector<std::string>{});
  const auto flat = node->declare_parameter("test_configs", std::vector<double>{});
  const auto n_samples = node->declare_parameter<int64_t>("n_samples", 2000);
  const auto seed = node->declare_parameter<int64_t>("seed", 1);
  const auto pm = node->declare_parameter("payload_mass", 0.0);
  const auto pc = node->declare_parameter("payload_com", std::vector<double>{0.0, 0.0, 0.0});
  const auto log = node->get_logger();

  std_msgs::msg::String desc;
  if (!waitFor(node, "/robot_description", rclcpp::QoS(1).reliable().transient_local(), 10.0,
               desc))
  {
    RCLCPP_ERROR(log, "/robot_description non ricevuto: scena avviata?");
    return 1;
  }
  officina_control::GravityModel model;
  std::string err;
  if (!model.init(desc.data, base, tip, err)) {
    RCLCPP_ERROR(log, "modello KDL: %s", err.c_str());
    return 1;
  }
  const auto n = static_cast<Eigen::Index>(model.size());
  std::ostringstream jn;
  for (const auto & j : model.joints()) {jn << j.name << ' ';}
  RCLCPP_INFO(log, "catena %s -> %s, %ld giunti: %s", base.c_str(), tip.c_str(), n,
              jn.str().c_str());

  // Configurazioni: attuale (/joint_states) + quelle del yaml.
  std::vector<std::pair<std::string, Eigen::VectorXd>> configs;
  sensor_msgs::msg::JointState js;
  if (waitFor(node, "/joint_states", rclcpp::QoS(10), 5.0, js)) {
    Eigen::VectorXd q(n);
    bool ok = true;
    for (Eigen::Index i = 0; i < n; ++i) {
      const auto & name = model.joints()[static_cast<std::size_t>(i)].name;
      const auto it = std::find(js.name.begin(), js.name.end(), name);
      if (it == js.name.end()) {ok = false; break;}
      q(i) = js.position[static_cast<std::size_t>(it - js.name.begin())];
    }
    if (ok) {configs.emplace_back("attuale", q);}
  }
  if (flat.size() != names.size() * static_cast<std::size_t>(n)) {
    RCLCPP_WARN(log, "test_configs: attesi %zu valori (%zu nomi x %ld), trovati %zu: ignorati",
                names.size() * static_cast<std::size_t>(n), names.size(), n, flat.size());
  } else {
    for (std::size_t k = 0; k < names.size(); ++k) {
      configs.emplace_back(names[k], Eigen::Map<const Eigen::VectorXd>(
          flat.data() + k * static_cast<std::size_t>(n), n));
    }
  }

  const Eigen::Vector3d com(pc[0], pc[1], pc[2]);
  for (const double mass : {0.0, pm}) {
    model.setPayload(mass, com);
    std::cout << "\n=== carico " << mass << " kg ===\n";
    double alpha_cfg = 0.0;
    for (const auto & [name, q] : configs) {
      const double a = spectralNorm(model.gravityJacobian(q));
      alpha_cfg = std::max(alpha_cfg, a);
      std::cout << "  " << name << ": q " << fmt(q, 3) << "\n      g(q) " << fmt(model.gravity(q))
                << " Nm, ||dg/dq|| " << a << " Nm/rad\n";
    }
    std::mt19937 rng(static_cast<unsigned>(seed));
    double alpha = alpha_cfg;
    Eigen::VectorXd q_worst(n);
    Eigen::VectorXd g_max = Eigen::VectorXd::Zero(n);
    for (int s = 0; s < n_samples; ++s) {
      Eigen::VectorXd q(n);
      for (Eigen::Index i = 0; i < n; ++i) {
        const auto & j = model.joints()[static_cast<std::size_t>(i)];
        q(i) = std::uniform_real_distribution<double>(j.lower, j.upper)(rng);
      }
      g_max = g_max.cwiseMax(model.gravity(q).cwiseAbs());
      const double a = spectralNorm(model.gravityJacobian(q));
      if (a > alpha) {alpha = a; q_worst = q;}
    }
    std::cout << "  alfa sulle configurazioni di prova: " << alpha_cfg << " Nm/rad\n"
              << "  alfa su " << n_samples << " configurazioni casuali + prova: " << alpha
              << " Nm/rad\n  |g| max per giunto (campioni): " << fmt(g_max, 1) << " Nm\n"
              << "  => condizione sufficiente: Kp_i > " << alpha << " per ogni giunto\n";
  }
  rclcpp::shutdown();
  return 0;
}
