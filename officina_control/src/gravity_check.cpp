// gravity_check (Step 4a.6.1, esteso al 4a.6.2): numeri del modello per scegliere e
// giustificare Kp e Kd del PD con compensazione di gravita' g(q_d).
//
// Con la scena avviata (position o effort), legge /robot_description e /joint_states e stampa:
//   1. g(q) e B_ii(q) nella configurazione attuale e nelle configurazioni di prova (yaml),
//      senza e con la lamiera agganciata;
//   2. alfa = max ||dg/dq||_2 (norma spettrale, differenze finite) su n_samples configurazioni
//      casuali entro i limiti URDF e sulle configurazioni di prova, senza e con lamiera;
//      (4a.6.2) alfa_i = max sum_j |dg_i/dq_j| (somma dei moduli della riga i di dg/dq);
//   3. (4a.6.2, solo se il nodo pd_gravity_controller e' attivo, cioe' in effort) la tabella di
//      progetto dei guadagni CARICATI nel nodo (letti dal vivo con il servizio dei parametri).
//      Modello per giunto J_i q_i'' = tau_i (controllo decentralizzato, J_i = B_ii(q)),
//      campionamento T con ZOH e ritardo dell'anello via topic di d cicli.
// Condizioni verificate per ogni giunto (J dalle configurazioni di prova = quelle della missione):
//   - stabilita' della regolazione (con lamiera): basta Kp + dg/dq(q) definita positiva per ogni q.
//     Teorema del corso: min_i Kp_i > alfa. Versione per giunto (cerchi di Gershgorin, sempre
//     sufficiente): Kp_i > alfa_i. Il polso quasi non sente la gravita' (alfa_i ~ 0);
//   - zeta = Kd / (2 sqrt(Kp J)) >= min_zeta, con la J piu' grande (lamiera: piu' sovraelongazione);
//   - anello di velocita' discreto con ritardo d: Kd T / J < 2 sin(pi / (2 (2d + 1)))
//     (2 senza ritardo, 1 con d = 1, 0.618 con d = 2), con la J piu' piccola (caso peggiore);
//   - margine di fase PM = atan(wc Kd / Kp) - wc tau_e >= min_phase_margin_deg, dove
//     |L(j wc)| = 1 per L(s) = (Kp + Kd s) e^(-s tau_e) / (J s^2) e tau_e = (0.5 + d) T
//     (mezzo periodo per lo ZOH + d periodi di ritardo); minimo sulla J piu' piccola e piu' grande;
//   - coppia sul gradino di prova (pd_step_test): Kp A + |g|max con lamiera <= max_tau_ratio tau_max;
//   - anello di velocita' accoppiato: rho = T max eig(B(q)^-1 Kd) <= max_rho sulle configurazioni
//     di prova (con a1-a3-a5 quasi allineati un modo leggero vede la somma dei Kd: 4a.6.2).
//
//   ros2 run officina_control gravity_check --ros-args --params-file $(ros2 pkg prefix officina_control)/share/officina_control/config/gravity_check.yaml
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <limits>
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

constexpr double kPi = 3.14159265358979323846;

double spectralNorm(const Eigen::MatrixXd & A)
{
  return Eigen::JacobiSVD<Eigen::MatrixXd>(A).singularValues()(0);
}

// Margine di fase [deg] del PD su J s^2 con ritardo equivalente tau_e.
double phaseMarginDeg(double kp, double kd, double J, double tau_e)
{
  // |L(j w)| = 1  <=>  J^2 w^4 - Kd^2 w^2 - Kp^2 = 0
  const double w2 = (kd * kd + std::sqrt(kd * kd * kd * kd + 4.0 * J * J * kp * kp)) / (2.0 * J * J);
  const double wc = std::sqrt(w2);
  return (std::atan2(wc * kd, kp) - wc * tau_e) * 180.0 / kPi;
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

// Risultati per un valore del carico.
struct Stats
{
  double alpha{0.0};
  Eigen::VectorXd alpha_i;               // max sum_j |dg_i/dq_j| per giunto
  Eigen::VectorXd g_max, j_min, j_max;   // campioni + prova (informativi)
  Eigen::VectorXd j_cfg_min, j_cfg_max;  // solo configurazioni di prova (progetto)
};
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
  // 4a.6.2: progetto dei guadagni
  const auto pi = node->declare_parameter("payload_inertia", std::vector<double>{0.0, 0.0, 0.0});
  const auto pd_node = node->declare_parameter("pd_node", std::string("pd_gravity_controller"));
  const auto T = node->declare_parameter("control_period", 0.002);
  const auto d = node->declare_parameter<int64_t>("loop_delay_cycles", 2);
  const auto min_pm = node->declare_parameter("min_phase_margin_deg", 45.0);
  const auto min_zeta = node->declare_parameter("min_zeta", 0.7);
  const auto step_a = node->declare_parameter("step_amplitude", 0.1);
  const auto max_tau_ratio = node->declare_parameter("max_tau_ratio", 0.8);
  const auto max_rho = node->declare_parameter("max_rho", 0.6);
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
  const Eigen::Vector3d inertia(pi.size() == 3 ? Eigen::Vector3d(pi[0], pi[1], pi[2]) :
                                Eigen::Vector3d::Zero());
  std::vector<Stats> stats;
  for (const double mass : {0.0, pm}) {
    model.setPayload(mass, com, inertia);
    Stats st;
    const double inf = std::numeric_limits<double>::infinity();
    st.alpha_i = Eigen::VectorXd::Zero(n);
    st.g_max = Eigen::VectorXd::Zero(n);
    st.j_min = Eigen::VectorXd::Constant(n, inf);
    st.j_max = Eigen::VectorXd::Zero(n);
    st.j_cfg_min = Eigen::VectorXd::Constant(n, inf);
    st.j_cfg_max = Eigen::VectorXd::Zero(n);
    std::cout << "\n=== carico " << mass << " kg ===\n";
    double alpha_cfg = 0.0;
    for (const auto & [name, q] : configs) {
      const Eigen::MatrixXd dg = model.gravityJacobian(q);
      const double a = spectralNorm(dg);
      const Eigen::VectorXd jd = model.massMatrix(q).diagonal();
      alpha_cfg = std::max(alpha_cfg, a);
      st.alpha_i = st.alpha_i.cwiseMax(dg.cwiseAbs().rowwise().sum());
      st.j_cfg_min = st.j_cfg_min.cwiseMin(jd);
      st.j_cfg_max = st.j_cfg_max.cwiseMax(jd);
      st.j_min = st.j_min.cwiseMin(jd);
      st.j_max = st.j_max.cwiseMax(jd);
      std::cout << "  " << name << ": q " << fmt(q, 3) << "\n      g(q) " << fmt(model.gravity(q))
                << " Nm, ||dg/dq|| " << a << " Nm/rad\n      B_ii(q) " << fmt(jd, 4)
                << " kg m^2\n";
    }
    std::mt19937 rng(static_cast<unsigned>(seed));
    double alpha = alpha_cfg;
    for (int s = 0; s < n_samples; ++s) {
      Eigen::VectorXd q(n);
      for (Eigen::Index i = 0; i < n; ++i) {
        const auto & j = model.joints()[static_cast<std::size_t>(i)];
        q(i) = std::uniform_real_distribution<double>(j.lower, j.upper)(rng);
      }
      st.g_max = st.g_max.cwiseMax(model.gravity(q).cwiseAbs());
      const Eigen::VectorXd jd = model.massMatrix(q).diagonal();
      st.j_min = st.j_min.cwiseMin(jd);
      st.j_max = st.j_max.cwiseMax(jd);
      const Eigen::MatrixXd dg = model.gravityJacobian(q);
      alpha = std::max(alpha, spectralNorm(dg));
      st.alpha_i = st.alpha_i.cwiseMax(dg.cwiseAbs().rowwise().sum());
    }
    st.alpha = alpha;
    std::cout << "  alfa sulle configurazioni di prova: " << alpha_cfg << " Nm/rad\n"
              << "  alfa su " << n_samples << " configurazioni casuali + prova: " << alpha
              << " Nm/rad\n  alfa_i (righe di dg/dq): " << fmt(st.alpha_i, 2) << " Nm/rad\n"
              << "  |g| max per giunto (campioni): " << fmt(st.g_max, 1) << " Nm\n"
              << "  B_ii min / max (campioni + prova): " << fmt(st.j_min, 4) << " / "
              << fmt(st.j_max, 4) << " kg m^2\n"
              << "  => condizione sufficiente: Kp_i > " << alpha << " per ogni giunto "
              << "(per giunto: Kp_i > alfa_i)\n";
    stats.push_back(st);
  }

  // ---- 3. Tabella di progetto con i guadagni caricati nel PD (4a.6.2) ----
  auto pc_client = std::make_shared<rclcpp::SyncParametersClient>(node, pd_node);
  if (!pc_client->wait_for_service(std::chrono::seconds(2))) {
    std::cout << "\n(" << pd_node << " non attivo: tabella dei guadagni saltata; serve la scena "
              "con command_interface:=effort)\n";
    rclcpp::shutdown();
    return 0;
  }
  const auto params = pc_client->get_parameters({"kp", "kd", "effort_limit_scale"},
                                                std::chrono::seconds(2));
  if (params.size() != 3 ||
      params[0].get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY ||
      params[1].get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY ||
      params[0].as_double_array().size() != static_cast<std::size_t>(n) ||
      params[1].as_double_array().size() != static_cast<std::size_t>(n))
  {
    RCLCPP_ERROR(log, "parametri kp/kd di %s non letti", pd_node.c_str());
    rclcpp::shutdown();
    return 1;
  }
  const auto kp = params[0].as_double_array();
  const auto kd = params[1].as_double_array();
  const double scale = params[2].get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE ?
    params[2].as_double() : 1.0;

  const Stats & s0 = stats.front();   // senza carico: J minima (stabilita')
  const Stats & s1 = stats.back();    // con lamiera: J massima, alfa, alfa_i e |g| peggiori
  const double tau_e = (0.5 + static_cast<double>(d)) * T;
  const double a_lim = 2.0 * std::sin(kPi / (2.0 * (2.0 * static_cast<double>(d) + 1.0)));
  std::printf("\n=== progetto dei guadagni caricati in %s (PD decentralizzato, J_i = B_ii) ===\n"
              "T = %.4f s, ritardo d = %ld cicli -> tau_e = (0.5 + d) T = %.1f ms; "
              "alfa con lamiera = %.1f Nm/rad\n"
              "soglie: Kp/alfa_i > 1, zeta >= %.2f, Kd*T/J < %.3f, PM >= %.0f deg, "
              "Kp <= Kp_max(tau) = (%.2f tau_max - |g|max) / %.2f\n"
              "(Kp/alfa < 1 segnato con *: non vale il teorema con alfa unico, vale quello per giunto)\n\n",
              pd_node.c_str(), T, static_cast<long>(d), tau_e * 1e3, s1.alpha, min_zeta, a_lim,
              min_pm, max_tau_ratio, step_a);
  std::printf("%-9s %7s %7s %7s %6s %8s %8s %6s %5s %7s %6s %11s  %s\n", "giunto", "J_min",
              "J_max", "Kp", "Kd", "Kp/alfa", "Kp/alfa_i", "wn", "zeta", "Kd*T/J", "PM",
              "Kp_max(tau)", "esito");
  int bad = 0;
  for (Eigen::Index i = 0; i < n; ++i) {
    const auto k = static_cast<std::size_t>(i);
    const double jmin = s0.j_cfg_min(i);    // senza carico: caso peggiore per il ritardo
    const double jmax = s1.j_cfg_max(i);    // con lamiera: caso con meno smorzamento
    const double wn = std::sqrt(kp[k] / jmin);
    const double zeta = kd[k] / (2.0 * std::sqrt(kp[k] * jmax));
    const double a = kd[k] * T / jmin;
    const double pmar = std::min(phaseMarginDeg(kp[k], kd[k], jmin, tau_e),
                                 phaseMarginDeg(kp[k], kd[k], jmax, tau_e));
    const double tau_max = scale * model.joints()[k].effort;
    const double kp_max = (max_tau_ratio * tau_max - s1.g_max(i)) / step_a;
    // alfa_i ~ 0 (polso): il rapporto non ha senso, si stampa un valore grande
    const double r_i = s1.alpha_i(i) > 1e-6 ? kp[k] / s1.alpha_i(i) : 999.0;
    std::string esito;
    if (kp[k] <= s1.alpha_i(i)) {esito += " Kp<=alfa_i";}
    if (zeta < min_zeta) {esito += " zeta";}
    if (a >= a_lim) {esito += " Kd*T/J";}
    if (pmar < min_pm) {esito += " PM";}
    if (kp[k] > kp_max) {esito += " coppia";}
    if (esito.empty()) {esito = "OK";} else {++bad; esito = "!!" + esito;}
    std::printf("%-9s %7.4f %7.4f %7.1f %6.2f %7.2f%s %8.1f %6.1f %5.2f %7.3f %6.1f %11.0f  %s\n",
                model.joints()[k].name.c_str(), jmin, jmax, kp[k], kd[k], kp[k] / s1.alpha,
                kp[k] > s1.alpha ? " " : "*", r_i, wn, zeta, a, pmar, kp_max, esito.c_str());
  }
  // Anello di velocita' ACCOPPIATO: B(q) qdd = -Kd qdot, campionato con ritardo d. Stabile se
  // rho = T * max autovalore di B^-1 Kd < a_lim: e' il criterio Kd*T/J con la matrice B piena.
  // Senza carico (B piu' piccola = caso peggiore), sulle configurazioni di prova.
  model.setPayload(0.0, com, inertia);
  const Eigen::VectorXd kdv = Eigen::Map<const Eigen::VectorXd>(kd.data(), n);
  double rho = 0.0;
  std::printf("\nanello di velocita' accoppiato: rho = T * max eig(B^-1 Kd), soglia %.2f "
              "(limite %.3f con d = %ld)\n", max_rho, a_lim, static_cast<long>(d));
  for (const auto & [name, q] : configs) {
    Eigen::GeneralizedSelfAdjointEigenSolver<Eigen::MatrixXd> es(
        Eigen::MatrixXd(kdv.asDiagonal()), model.massMatrix(q));
    const double r = T * es.eigenvalues().maxCoeff();
    rho = std::max(rho, r);
    std::printf("  %-12s rho %.3f%s\n", name.c_str(), r, r > max_rho ? "  !!" : "");
  }
  if (rho > max_rho) {++bad;}

  std::printf("\nJ_min / J_max: B_ii minima senza carico / massima con lamiera, nelle configurazioni "
              "di prova.\nwn = sqrt(Kp/J_min); zeta con J_max; PM = minimo tra J_min e J_max.\n"
              "=> %s\n", bad == 0 ? "tutti i giunti entro le soglie" :
              "giunti fuori soglia (!!): rivedere Kp/Kd");
  rclcpp::shutdown();
  return 0;
}
