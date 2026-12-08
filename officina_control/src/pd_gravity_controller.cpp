// pd_gravity_controller (Step 4a.6.1 regolazione, 4a.6.3 traiettorie): PD con compensazione di
// gravita' per l'iiwa in effort.
//
//   tau = Kp (q_ref - q) - Kd qdot + g(q_d)
//
// - Regolazione (4a.6.1): q_ref = q_d fisso (target iniziale, ~/target).
// - Traiettorie (4a.6.3): action FollowJointTrajectory, la stessa interfaccia del JTC (MoveIt non
//   vede differenze). Durante un goal q_ref = q_d(t), interpolazione cubica di Hermite tra i punti
//   della traiettoria (posizioni e velocita' agli estremi, D4); q_d = ultimo punto (q_d finale):
//   g(q_d) si calcola una volta per goal (D2); il termine derivativo resta -Kd qdot anche durante
//   il moto (D1). Fine del goal (D3): SUCCEEDED quando la traiettoria e' finita e
//   max|q_d - q| < goal_tolerance; ABORTED se non ci arriva entro goal_time_tolerance dopo la
//   fine. Dopo la fine q_ref = q_d fisso: si torna alla regolazione.
// - Un goal alla volta, non interrompibile: goal nuovi e cancel vengono rifiutati, ~/target e'
//   ignorato durante un goal. Ogni goal finisce da solo (al massimo fine + goal_time_tolerance).
// - Tempo della traiettoria = stamp di /joint_states (simulato): parte dal primo /joint_states
//   dopo l'accettazione; header.stamp del goal ignorato. Se il primo punto ha tempo > 0 (goal da
//   terminale), il punto 0 e' il riferimento attuale, fermo (come il JTC parte dallo stato attuale).
// - g(q_d) si calcola con KDL una volta per target/goal (e a ogni attach/detach della lamiera),
//   non nell'anello: nell'anello restano un PD e un vettore costante.
// - Stabilita' (regolazione): Kp_i > alfa_i, piu' i limiti dovuti al ritardo (gravity_check).
// - Anello guidato da /joint_states (joint_state_broadcaster, 500 Hz simulati): niente timer, il
//   calcolo segue la simulazione.
// - Coppie su effort_controllers/JointGroupEffortController (topic <controller>/commands),
//   saturate alla coppia massima dell'URDF.
// - Lamiera: su /iiwa/workpiece/attach la massa entra nel modello (baricentro nel frame tool0),
//   su /detach esce; g(q_d) si ricalcola sullo stesso q_d (anche durante un goal).
// - ~/holding (Bool, latched): true quando il braccio e' rimasto fermo sul target iniziale per
//   holding_time secondi simulati (allo spawn e' in home ma sta gia' cadendo). props_manager lo
//   aspetta prima di creare la lamiera.
// - ~/target (JointState, posizioni nell'ordine dei giunti o per nome): nuovo target di
//   regolazione, per i test (taratura 4a.6.2).
#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include "officina_control/gravity_model.hpp"

using std::placeholders::_1;
using std::placeholders::_2;
using FollowJT = control_msgs::action::FollowJointTrajectory;
using GoalHandleFollowJT = rclcpp_action::ServerGoalHandle<FollowJT>;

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

// Punto della traiettoria nell'ordine dei giunti del PD: tempo dall'inizio [s], posizioni [rad],
// velocita' [rad/s].
struct TrajPoint
{
  double t{0.0};
  Eigen::VectorXd q, v;
};
}  // namespace

class PdGravityController : public rclcpp::Node
{
public:
  PdGravityController()
  : Node("pd_gravity_controller")
  {
    joints_ = declare_parameter("joints", std::vector<std::string>{});
    base_link_ = declare_parameter("base_link", std::string("world"));
    tip_link_ = declare_parameter("tip_link", std::string("tool0"));
    const auto kp = declare_parameter("kp", std::vector<double>{});
    const auto kd = declare_parameter("kd", std::vector<double>{});
    const auto q0 = declare_parameter("initial_target", std::vector<double>{});   // dal launch
    effort_scale_ = declare_parameter("effort_limit_scale", 1.0);
    payload_mass_ = declare_parameter("payload_mass", 0.0);
    const auto com = declare_parameter("payload_com", std::vector<double>{0.0, 0.0, 0.0});
    hold_pos_tol_ = declare_parameter("holding_pos_tol", 0.01);
    hold_vel_tol_ = declare_parameter("holding_vel_tol", 0.05);
    hold_time_ = declare_parameter("holding_time", 1.0);
    goal_tol_ = declare_parameter("goal_tolerance", 0.005);            // D3 [rad]
    goal_time_tol_ = declare_parameter("goal_time_tolerance", 1.0);    // D3 [s] dopo la fine
    const auto cmd_topic = declare_parameter("command_topic",
                                             std::string("/iiwa_effort_controller/commands"));
    const auto attach_topic = declare_parameter("attach_topic",
                                                std::string("/iiwa/workpiece/attach"));
    const auto detach_topic = declare_parameter("detach_topic",
                                                std::string("/iiwa/workpiece/detach"));

    const auto n = joints_.size();
    if (n == 0 || kp.size() != n || kd.size() != n || q0.size() != n || com.size() != 3) {
      throw std::runtime_error("parametri incoerenti: joints, kp, kd, initial_target (n) e "
                               "payload_com (3)");
    }
    kp_ = Eigen::Map<const Eigen::VectorXd>(kp.data(), n);
    kd_ = Eigen::Map<const Eigen::VectorXd>(kd.data(), n);
    q_d_ = Eigen::Map<const Eigen::VectorXd>(q0.data(), n);
    payload_com_ = Eigen::Vector3d(com[0], com[1], com[2]);
    q_.setZero(n);
    qdot_.setZero(n);
    track_max_.setZero(n);
    idx_.assign(n, -1);

    cmd_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(cmd_topic, 10);
    holding_pub_ = create_publisher<std_msgs::msg::Bool>(
        "~/holding", rclcpp::QoS(1).reliable().transient_local());

    // URDF dallo stesso robot_state_publisher che lo da' a Gazebo (topic latched).
    desc_sub_ = create_subscription<std_msgs::msg::String>(
        "/robot_description", rclcpp::QoS(1).reliable().transient_local(),
        std::bind(&PdGravityController::onDescription, this, _1));
    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", rclcpp::QoS(10), std::bind(&PdGravityController::onJointState, this, _1));
    target_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "~/target", 10, std::bind(&PdGravityController::onTarget, this, _1));
    attach_sub_ = create_subscription<std_msgs::msg::Empty>(
        attach_topic, 10, [this](std_msgs::msg::Empty::ConstSharedPtr) {setPayload(true);});
    detach_sub_ = create_subscription<std_msgs::msg::Empty>(
        detach_topic, 10, [this](std_msgs::msg::Empty::ConstSharedPtr) {setPayload(false);});

    // 4a.6.3: stesso nome dell'action del JTC -> /pd_gravity_controller/follow_joint_trajectory.
    // Executor a un thread (rclcpp::spin): callback dell'action e anello in sequenza, niente lock.
    action_server_ = rclcpp_action::create_server<FollowJT>(
        this, std::string(get_name()) + "/follow_joint_trajectory",
        std::bind(&PdGravityController::onGoal, this, _1, _2),
        std::bind(&PdGravityController::onCancel, this, _1),
        std::bind(&PdGravityController::onAccepted, this, _1));

    RCLCPP_INFO(get_logger(), "Kp %s", fmt(kp_, 1).c_str());
    RCLCPP_INFO(get_logger(), "Kd %s", fmt(kd_, 1).c_str());
    RCLCPP_INFO(get_logger(), "action %s/follow_joint_trajectory: goal_tolerance %.4f rad, "
                "goal_time_tolerance %.1f s", get_name(), goal_tol_, goal_time_tol_);
    RCLCPP_INFO(get_logger(), "target iniziale %s; attendo /robot_description...",
                fmt(q_d_, 3).c_str());
  }

private:
  void onDescription(const std_msgs::msg::String::ConstSharedPtr msg)
  {
    if (model_ready_) {return;}
    std::string err;
    if (!model_.init(msg->data, base_link_, tip_link_, err)) {
      RCLCPP_ERROR(get_logger(), "modello KDL: %s", err.c_str());
      return;
    }
    if (model_.size() != joints_.size()) {
      RCLCPP_ERROR(get_logger(), "la catena %s -> %s ha %zu giunti, attesi %zu",
                   base_link_.c_str(), tip_link_.c_str(), model_.size(), joints_.size());
      return;
    }
    tau_max_.resize(static_cast<Eigen::Index>(joints_.size()));
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      if (model_.joints()[i].name != joints_[i]) {
        RCLCPP_ERROR(get_logger(), "ordine dei giunti: KDL %s, parametro %s",
                     model_.joints()[i].name.c_str(), joints_[i].c_str());
        return;
      }
      tau_max_(static_cast<Eigen::Index>(i)) = effort_scale_ * model_.joints()[i].effort;
    }
    model_ready_ = true;
    updateGravityTarget("target iniziale");
    RCLCPP_INFO(get_logger(), "coppie massime (URDF x %.2f) %s", effort_scale_,
                fmt(tau_max_, 0).c_str());
  }

  // Anello di controllo: un comando per ogni /joint_states.
  void onJointState(const sensor_msgs::msg::JointState::ConstSharedPtr msg)
  {
    if (!model_ready_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "modello non pronto: nessuna coppia comandata");
      return;
    }
    if (!mapIndices(*msg)) {return;}
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      const auto k = static_cast<std::size_t>(idx_[i]);
      q_(static_cast<Eigen::Index>(i)) = msg->position[k];
      qdot_(static_cast<Eigen::Index>(i)) = k < msg->velocity.size() ? msg->velocity[k] : 0.0;
    }
    const double t_msg = rclcpp::Time(msg->header.stamp).seconds();

    // Riferimento: q_d fisso in regolazione, q_d(t) durante un goal (4a.6.3).
    Eigen::VectorXd q_ref = q_d_;
    double t_goal = 0.0;
    if (goal_) {
      if (goal_start_pending_) {      // primo /joint_states dopo l'accettazione: t = 0
        goal_t0_ = t_msg;
        goal_start_pending_ = false;
      }
      t_goal = t_msg - goal_t0_;
      q_ref = sample(t_goal);
    }

    Eigen::VectorXd tau = kp_.cwiseProduct(q_ref - q_) - kd_.cwiseProduct(qdot_) + g_d_;
    tau = tau.cwiseMax(-tau_max_).cwiseMin(tau_max_);

    std_msgs::msg::Float64MultiArray cmd;
    cmd.data.assign(tau.data(), tau.data() + tau.size());
    cmd_pub_->publish(cmd);

    if (goal_) {monitorGoal(t_goal, q_ref);}   // dopo l'invio: non ritarda la coppia

    if (!holding_sent_) {
      const Eigen::VectorXd e = q_d_ - q_;
      if (e.cwiseAbs().maxCoeff() < hold_pos_tol_ && qdot_.cwiseAbs().maxCoeff() < hold_vel_tol_) {
        if (hold_since_ < 0.0) {hold_since_ = t_msg;}
        if (t_msg - hold_since_ >= hold_time_) {
          std_msgs::msg::Bool b;
          b.data = true;
          holding_pub_->publish(b);
          holding_sent_ = true;
          RCLCPP_INFO(get_logger(), "braccio fermo sul target da %.1f s: errore max %.5f rad, "
                      "coppia %s Nm", hold_time_, e.cwiseAbs().maxCoeff(), fmt(tau, 1).c_str());
        }
      } else {
        hold_since_ = -1.0;
      }
    }
  }

  // ---------------------------------------------------------------- action (4a.6.3)
  rclcpp_action::GoalResponse onGoal(const rclcpp_action::GoalUUID &,
                                     std::shared_ptr<const FollowJT::Goal> goal)
  {
    if (!model_ready_) {
      RCLCPP_ERROR(get_logger(), "goal rifiutato: modello KDL non ancora pronto");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (goal_) {
      RCLCPP_ERROR(get_logger(), "goal rifiutato: un goal alla volta (quello attivo non e' finito)");
      return rclcpp_action::GoalResponse::REJECT;
    }
    std::vector<TrajPoint> traj;
    std::string err;
    if (!parseTrajectory(*goal, traj, err)) {
      RCLCPP_ERROR(get_logger(), "goal rifiutato: %s", err.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  // Goal non interrompibili: finiscono da soli (fine traiettoria + al massimo goal_time_tolerance).
  rclcpp_action::CancelResponse onCancel(const std::shared_ptr<GoalHandleFollowJT>)
  {
    RCLCPP_WARN(get_logger(), "cancel rifiutato: il goal finisce da solo (fine della traiettoria "
                "+ al massimo %.1f s)", goal_time_tol_);
    return rclcpp_action::CancelResponse::REJECT;
  }

  void onAccepted(const std::shared_ptr<GoalHandleFollowJT> gh)
  {
    std::string err;
    parseTrajectory(*gh->get_goal(), traj_, err);   // gia' validata in onGoal
    if (traj_.front().t > 0.0) {
      // Primo punto dopo t = 0 (es. goal da terminale): si parte dal riferimento attuale, fermo.
      traj_.insert(traj_.begin(), TrajPoint{0.0, q_d_, Eigen::VectorXd::Zero(q_d_.size())});
    }
    goal_ = gh;
    goal_start_pending_ = true;
    seg_ = 0;
    track_max_.setZero();
    q_d_ = traj_.back().q;           // q_d finale: g(q_d) una volta per goal (D2)
    updateGravityTarget("nuovo goal");
    RCLCPP_INFO(get_logger(), "goal accettato: %zu punti, durata %.2f s", traj_.size(),
                traj_.back().t);
  }

  // Traiettoria del goal -> punti nell'ordine dei giunti del PD. false + motivo se non valida:
  // servono tutti i giunti (niente goal parziali), dimensioni coerenti, tempi crescenti.
  bool parseTrajectory(const FollowJT::Goal & goal, std::vector<TrajPoint> & out,
                       std::string & err) const
  {
    const auto & tr = goal.trajectory;
    const std::size_t n = joints_.size();
    if (!goal.multi_dof_trajectory.joint_names.empty()) {
      err = "giunti multi-DOF non gestiti";
      return false;
    }
    if (tr.joint_names.size() != n) {
      err = "servono tutti i " + std::to_string(n) + " giunti, ne arrivano " +
        std::to_string(tr.joint_names.size());
      return false;
    }
    std::vector<std::size_t> col(n);   // col[i] = colonna del goal per il giunto i del PD
    for (std::size_t i = 0; i < n; ++i) {
      const auto it = std::find(tr.joint_names.begin(), tr.joint_names.end(), joints_[i]);
      if (it == tr.joint_names.end()) {
        err = "manca il giunto " + joints_[i];
        return false;
      }
      col[i] = static_cast<std::size_t>(it - tr.joint_names.begin());
    }
    if (tr.points.empty()) {
      err = "traiettoria senza punti";
      return false;
    }
    out.clear();
    out.reserve(tr.points.size() + 1);
    double t_prev = -1.0;
    for (std::size_t k = 0; k < tr.points.size(); ++k) {
      const auto & p = tr.points[k];
      const double t = rclcpp::Duration(p.time_from_start).seconds();
      if (p.positions.size() != n || (!p.velocities.empty() && p.velocities.size() != n)) {
        err = "punto " + std::to_string(k) + ": posizioni o velocita' di dimensione sbagliata";
        return false;
      }
      if (t < 0.0 || t <= t_prev) {
        err = "punto " + std::to_string(k) + ": time_from_start non crescente";
        return false;
      }
      TrajPoint tp;
      tp.t = t;
      tp.q.resize(static_cast<Eigen::Index>(n));
      tp.v.setZero(static_cast<Eigen::Index>(n));   // velocita' assenti = 0
      for (std::size_t i = 0; i < n; ++i) {
        const auto ii = static_cast<Eigen::Index>(i);
        tp.q(ii) = p.positions[col[i]];
        if (!p.velocities.empty()) {tp.v(ii) = p.velocities[col[i]];}
      }
      out.push_back(tp);
      t_prev = t;
    }
    return true;
  }

  // q_d(t): cubica di Hermite tra i punti k e k+1 (posizione e velocita' ai due estremi, D4):
  // q_d continua con la sua derivata. Prima del primo punto / dopo l'ultimo: punto estremo.
  Eigen::VectorXd sample(double t)
  {
    if (t <= traj_.front().t) {return traj_.front().q;}
    if (t >= traj_.back().t) {return traj_.back().q;}
    while (seg_ + 2 < traj_.size() && t >= traj_[seg_ + 1].t) {++seg_;}   // t cresce sempre
    const TrajPoint & a = traj_[seg_];
    const TrajPoint & b = traj_[seg_ + 1];
    const double h = b.t - a.t;
    const double s = (t - a.t) / h;
    const double h00 = (1.0 + 2.0 * s) * (1.0 - s) * (1.0 - s);
    const double h10 = s * (1.0 - s) * (1.0 - s);
    const double h01 = s * s * (3.0 - 2.0 * s);
    const double h11 = s * s * (s - 1.0);
    return h00 * a.q + (h10 * h) * a.v + h01 * b.q + (h11 * h) * b.v;
  }

  // Fine del goal (D3). Durante la traiettoria registra l'errore di inseguimento max per giunto
  // (dato per rivedere D2). Dopo: SUCCEEDED appena max|q_d - q| < goal_tolerance, ABORTED se non
  // succede entro goal_time_tolerance. In entrambi i casi poi resta la regolazione su q_d.
  void monitorGoal(double t, const Eigen::VectorXd & q_ref)
  {
    const double t_end = traj_.back().t;
    if (t <= t_end) {
      track_max_ = track_max_.cwiseMax((q_ref - q_).cwiseAbs());
      if (t < t_end) {return;}
    }
    const double err = (q_d_ - q_).cwiseAbs().maxCoeff();
    const bool ok = err < goal_tol_;
    if (!ok && t <= t_end + goal_time_tol_) {return;}

    std::ostringstream s;
    s.setf(std::ios::fixed);
    s.precision(4);
    s << "errore finale " << err << " rad, " << (t - t_end) << " s dopo la fine della traiettoria ("
      << t_end << " s)";
    auto result = std::make_shared<FollowJT::Result>();
    result->error_string = s.str();
    if (ok) {
      result->error_code = FollowJT::Result::SUCCESSFUL;
      goal_->succeed(result);
      RCLCPP_INFO(get_logger(), "goal SUCCEEDED: %s; inseguimento max %s rad", s.str().c_str(),
                  fmt(track_max_, 4).c_str());
    } else {
      result->error_code = FollowJT::Result::GOAL_TOLERANCE_VIOLATED;
      goal_->abort(result);
      RCLCPP_WARN(get_logger(), "goal ABORTED (tolleranza %.4f rad non raggiunta): %s; "
                  "inseguimento max %s rad", goal_tol_, s.str().c_str(), fmt(track_max_, 4).c_str());
    }
    goal_.reset();
    traj_.clear();
  }

  // ---------------------------------------------------------------- regolazione
  void onTarget(const sensor_msgs::msg::JointState::ConstSharedPtr msg)
  {
    if (goal_) {
      RCLCPP_WARN(get_logger(), "~/target ignorato: c'e' un goal attivo");
      return;
    }
    Eigen::VectorXd q = q_d_;
    if (msg->name.empty()) {
      if (msg->position.size() != joints_.size()) {
        RCLCPP_ERROR(get_logger(), "target senza nomi: servono %zu posizioni", joints_.size());
        return;
      }
      q = Eigen::Map<const Eigen::VectorXd>(msg->position.data(),
                                            static_cast<Eigen::Index>(joints_.size()));
    } else {
      for (std::size_t k = 0; k < msg->name.size() && k < msg->position.size(); ++k) {
        const auto it = std::find(joints_.begin(), joints_.end(), msg->name[k]);
        if (it != joints_.end()) {q(it - joints_.begin()) = msg->position[k];}
      }
    }
    q_d_ = q;
    updateGravityTarget("nuovo target");
  }

  void setPayload(bool attached)
  {
    if (!model_ready_) {return;}
    model_.setPayload(attached ? payload_mass_ : 0.0, payload_com_);
    updateGravityTarget(attached ? "lamiera agganciata" : "lamiera sganciata");
  }

  // g(q_d): una chiamata a KDL per target o goal (q_d = target fisso o q_d finale del goal).
  void updateGravityTarget(const char * why)
  {
    if (!model_ready_) {return;}
    g_d_ = model_.gravity(q_d_);
    RCLCPP_INFO(get_logger(), "%s: q_d %s, g(q_d) %s Nm (carico %.2f kg)", why,
                fmt(q_d_, 3).c_str(), fmt(g_d_, 2).c_str(), model_.payloadMass());
  }

  bool mapIndices(const sensor_msgs::msg::JointState & msg)
  {
    if (idx_[0] >= 0 && static_cast<std::size_t>(idx_[0]) < msg.name.size() &&
        msg.name[static_cast<std::size_t>(idx_[0])] == joints_[0])
    {
      return true;   // stesso ordine del messaggio precedente
    }
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      const auto it = std::find(msg.name.begin(), msg.name.end(), joints_[i]);
      if (it == msg.name.end() || static_cast<std::size_t>(it - msg.name.begin()) >=
          msg.position.size())
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "giunto %s assente in /joint_states",
                             joints_[i].c_str());
        idx_[0] = -1;
        return false;
      }
      idx_[i] = static_cast<int>(it - msg.name.begin());
    }
    return true;
  }

  std::vector<std::string> joints_;
  std::string base_link_, tip_link_;
  Eigen::VectorXd kp_, kd_, q_d_, g_d_, q_, qdot_, tau_max_;
  Eigen::Vector3d payload_com_;
  double effort_scale_{1.0}, payload_mass_{0.0}, hold_pos_tol_{0.01}, hold_vel_tol_{0.05},
    hold_time_{1.0}, hold_since_{-1.0};
  std::vector<int> idx_;
  officina_control::GravityModel model_;
  bool model_ready_{false}, holding_sent_{false};

  // Goal attivo (4a.6.3): nullptr = regolazione.
  std::shared_ptr<GoalHandleFollowJT> goal_;
  std::vector<TrajPoint> traj_;
  std::size_t seg_{0};               // tratto corrente di traj_
  double goal_t0_{0.0};              // stamp [s] del primo /joint_states del goal
  bool goal_start_pending_{false};
  double goal_tol_{0.005}, goal_time_tol_{1.0};
  Eigen::VectorXd track_max_;        // max |q_d(t) - q| per giunto durante la traiettoria

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr holding_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr desc_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_, target_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr attach_sub_, detach_sub_;
  rclcpp_action::Server<FollowJT>::SharedPtr action_server_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PdGravityController>());
  rclcpp::shutdown();
  return 0;
}
